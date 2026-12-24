//! Phase 7 — DFM-rs integration for Drafton.
//!
//! * **7.1 data adapter** — cad-IR `BRepTopology` + restored OCCT `Solid`s are adapted to
//!   `dfm_rs::BrepQuery`; original cad-IR `TopologyId`s (and OCCT TShape IDs for the direct
//!   STEP route) are preserved as `dfm_rs::TopologyId`. Quiddity recognised features are adapted
//!   to `dfm_rs::FeatureProvider`. No CAD parsing, tessellation, feature recognition or ray
//!   tracing is re-implemented here: faces/areas/containment come from cadrum/OCCT, samples come
//!   from the existing viewport mesh, and analytic ray intersections use the cad-IR surface
//!   descriptors verified against the OCCT trimmed face.
//! * **7.2 Ribbon tab** `DFM 分析` — process selection, run, rule management, overlays, report export.
//! * **7.3 3D interaction** — finding list, severity colouring, thickness / draft / tool-access /
//!   undercut overlays through the existing `build_model_vertices` colour hook, and face
//!   highlighting through the existing `resolve_highlight_triangles` / `feature_highlight_triangles`
//!   path (the same one used by feature recognition).
//! * **7.4 rule management** — process / material / equipment / tool configuration, rule
//!   enable/disable, threshold edits (data only, no recompilation), JSON/CSV rule pack import,
//!   rule pack save and JSON report export. Repeated parts (same `GeometryId`) share one cached
//!   analysis result across all placed instances.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::{Path, PathBuf};

use cad_ir::topology::{
    BRepFace, BRepTopology, CurveGeometry, Orientation, SurfaceGeometry,
    TopologyId as IrTopologyId,
};
use cadrum::{DVec3, Face, Mesh, Solid};
use dfm_rs::context::{AdditiveProcess, LengthUnit, ToolConfig};
use dfm_rs::input::{
    Aabb, AnalyticSurface, BrepQuery, CurveKind, DihedralKind, EdgeProperties, EntityKind,
    EntityRef, FaceProperties, FeatureId, FeatureKind, FeatureProvider, ManufacturingFeature,
    RayHit, SurfaceKind, SurfaceSample, TopologyId, Vec3,
};
use dfm_rs::rules::{self, RulePackBuilder, RuleSet};
use dfm_rs::violation::AttributeValue;
use dfm_rs::{AnalysisContext, CheckStatus, ManufacturingProcess, ProcessAnalysis, RuleMode, Severity};

const MAX_SAMPLES_PER_FACE: usize = 48;

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn dv(p: Vec3) -> DVec3 {
    DVec3::new(p.x, p.y, p.z)
}

fn vd(p: DVec3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn ir_id(id: u64) -> IrTopologyId {
    IrTopologyId(id)
}

// ===========================================================================
// 7.1 Geometry adapter: cad-IR B-Rep + restored OCCT solids -> dfm_rs::BrepQuery
// ===========================================================================

/// Read-only `dfm_rs::BrepQuery` over one cad-IR `BRepTopology` definition.
///
/// * `face_ids` / `edge_ids` / `vertex_ids` are the original cad-IR `TopologyId`s.
/// * Areas, centroids, outward normals, containment, bounding box and trimmed-face
///   membership come from the restored OCCT `Solid`s (cadrum) via `occt_face_ids` /
///   `occt_edge_ids`; no second B-Rep is built. When a geometry has no restored
///   exact solid (B-Rep recovery rejected upstream), face area and centroid fall
///   back to the mapped viewport tessellation and are flagged in the result notes.
/// * Surface classification and analytic descriptors come from the cad-IR
///   `SurfaceGeometry` / `CurveGeometry` records.
/// * `sample_face` reuses the existing viewport mesh (per-vertex exact normals) mapped
///   to cad-IR face ids; no tessellation is generated here.
/// * `cast_ray` intersects the ray with the cad-IR analytic surface descriptors and
///   verifies each hit against the trimmed OCCT face with `Face::project`.
pub struct DfmBrep<'a> {
    brep: &'a BRepTopology,
    solids: &'a [Solid],
    occt_faces: HashMap<u64, &'a Face>,
    occt_edges: HashMap<u64, &'a cadrum::Edge>,
    face_to_occt: &'a HashMap<IrTopologyId, u64>,
    edge_to_occt: &'a HashMap<IrTopologyId, u64>,
    face_ids: Vec<TopologyId>,
    edge_ids: Vec<TopologyId>,
    vertex_ids: Vec<TopologyId>,
    face_pos: HashMap<u64, usize>,
    edge_pos: HashMap<u64, usize>,
    neighbors: HashMap<u64, Vec<TopologyId>>,
    shared_edges: HashMap<(u64, u64), Vec<TopologyId>>,
    edge_faces: HashMap<u64, Vec<TopologyId>>,
    samples: HashMap<u64, Vec<SurfaceSample>>,
    /// Area-weighted tessellation area and centroid per cad-IR face id; only used
    /// when no restored OCCT face exists for the face.
    tess: HashMap<u64, (f64, Vec3)>,
    bbox: Option<Aabb>,
    hit_tolerance: f64,
    pub occt_face_count: usize,
}

impl<'a> DfmBrep<'a> {
    pub fn new(
        brep: &'a BRepTopology,
        solids: &'a [Solid],
        face_to_occt: &'a HashMap<IrTopologyId, u64>,
        edge_to_occt: &'a HashMap<IrTopologyId, u64>,
        mesh: Option<&Mesh>,
        tri_faces: &[Option<u64>],
    ) -> Self {
        let mut occt_faces = HashMap::new();
        let mut occt_edges = HashMap::new();
        for solid in solids {
            for face in solid.iter_face() {
                occt_faces.entry(face.id()).or_insert(face);
            }
            for edge in solid.iter_edge() {
                occt_edges.entry(edge.id()).or_insert(edge);
            }
        }
        let mut face_ids: Vec<TopologyId> = brep.faces.iter().map(|f| TopologyId(f.id.0)).collect();
        face_ids.sort_by_key(|t| t.0);
        face_ids.dedup();
        let mut edge_ids: Vec<TopologyId> = brep.edges.iter().map(|e| TopologyId(e.id.0)).collect();
        edge_ids.sort_by_key(|t| t.0);
        edge_ids.dedup();
        let mut vertex_ids: Vec<TopologyId> = brep.vertices.iter().map(|v| TopologyId(v.id.0)).collect();
        vertex_ids.sort_by_key(|t| t.0);
        vertex_ids.dedup();
        let face_pos: HashMap<u64, usize> =
            brep.faces.iter().enumerate().map(|(i, f)| (f.id.0, i)).collect();
        let edge_pos: HashMap<u64, usize> =
            brep.edges.iter().enumerate().map(|(i, e)| (e.id.0, i)).collect();

        // Face adjacency from cad-IR edge incidence (p-curves + wires).
        let mut edge_faces: HashMap<u64, Vec<TopologyId>> = HashMap::new();
        for face in &brep.faces {
            let mut eids: Vec<u64> = face.edge_curves.iter().map(|ec| ec.edge.0).collect();
            for wire_id in &face.wires {
                if let Some(wire) = brep.wires.iter().find(|w| w.id == *wire_id) {
                    eids.extend(wire.edges.iter().map(|e| e.0));
                    eids.extend(wire.edge_uses.iter().map(|u| u.edge.0));
                }
            }
            eids.sort_unstable();
            eids.dedup();
            for e in eids {
                edge_faces.entry(e).or_default().push(TopologyId(face.id.0));
            }
        }
        for list in edge_faces.values_mut() {
            list.sort_by_key(|t| t.0);
            list.dedup();
        }
        let mut neighbors: HashMap<u64, Vec<TopologyId>> = HashMap::new();
        let mut shared_edges: HashMap<(u64, u64), Vec<TopologyId>> = HashMap::new();
        for face in &brep.faces {
            let fid = face.id.0;
            let mut nb: Vec<TopologyId> = Vec::new();
            for (edge, faces) in &edge_faces {
                if !faces.iter().any(|t| t.0 == fid) {
                    continue;
                }
                for other in faces {
                    if other.0 != fid {
                        nb.push(*other);
                        let key = (fid.min(other.0), fid.max(other.0));
                        shared_edges.entry(key).or_default().push(TopologyId(*edge));
                    }
                }
            }
            nb.sort_by_key(|t| t.0);
            nb.dedup();
            neighbors.insert(fid, nb);
        }
        for list in shared_edges.values_mut() {
            list.sort_by_key(|t| t.0);
            list.dedup();
        }

        let bbox = if !solids.is_empty() {
            let mut min = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut max = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for solid in solids {
                let [a, b] = solid.bounding_box();
                for p in [vd(a), vd(b)] {
                    min = Vec3::new(min.x.min(p.x), min.y.min(p.y), min.z.min(p.z));
                    max = Vec3::new(max.x.max(p.x), max.y.max(p.y), max.z.max(p.z));
                }
            }
            let aabb = Aabb { min, max };
            aabb.is_valid().then_some(aabb)
        } else {
            Aabb::from_points(brep.vertices.iter().map(|v| v3(v.point.0)))
        };
        let diag = bbox.map(|b| b.size().norm()).unwrap_or(100.0);
        let hit_tolerance = (diag * 1.0e-5).clamp(1.0e-4, 1.0e-2);
        let samples = Self::build_samples(brep, mesh, tri_faces, &occt_faces, face_to_occt);
        let tess = Self::build_tess_stats(brep, mesh, tri_faces);
        let occt_face_count = occt_faces.len();
        Self {
            brep,
            solids,
            occt_faces,
            occt_edges,
            face_to_occt,
            edge_to_occt,
            face_ids,
            edge_ids,
            vertex_ids,
            face_pos,
            edge_pos,
            neighbors,
            shared_edges,
            edge_faces,
            samples,
            tess,
            bbox,
            hit_tolerance,
            occt_face_count,
        }
    }

    fn occt_face(&self, id: &IrTopologyId) -> Option<&'a Face> {
        self.face_to_occt.get(id).and_then(|oid| self.occt_faces.get(oid)).copied()
    }

    fn occt_edge(&self, id: &IrTopologyId) -> Option<&'a cadrum::Edge> {
        self.edge_to_occt.get(id).and_then(|oid| self.occt_edges.get(oid)).copied()
    }

    fn build_samples(
        brep: &BRepTopology,
        mesh: Option<&Mesh>,
        tri_faces: &[Option<u64>],
        occt_faces: &HashMap<u64, &Face>,
        face_to_occt: &HashMap<IrTopologyId, u64>,
    ) -> HashMap<u64, Vec<SurfaceSample>> {
        let mut out: HashMap<u64, Vec<SurfaceSample>> = HashMap::new();
        let Some(mesh) = mesh else { return out };
        let tri_count = mesh.indices.len() / 3;
        if tri_faces.len() != tri_count || tri_count == 0 {
            return out;
        }
        let valid_faces: HashSet<u64> = brep.faces.iter().map(|f| f.id.0).collect();
        let has_normals = mesh.normals.len() == mesh.vertices.len();
        let mut buckets: HashMap<u64, Vec<usize>> = HashMap::new();
        let mut seen: HashMap<u64, HashSet<(i64, i64, i64)>> = HashMap::new();
        for t in 0..tri_count {
            let Some(fid) = tri_faces[t] else { continue };
            if !valid_faces.contains(&fid) {
                continue;
            }
            let verts = buckets.entry(fid).or_default();
            let keys = seen.entry(fid).or_default();
            for &vi in &mesh.indices[t * 3..t * 3 + 3] {
                if vi >= mesh.vertices.len() {
                    continue;
                }
                let p = mesh.vertices[vi];
                if !p.is_finite() {
                    continue;
                }
                let key = (
                    (p.x * 1.0e4).round() as i64,
                    (p.y * 1.0e4).round() as i64,
                    (p.z * 1.0e4).round() as i64,
                );
                if keys.insert(key) {
                    verts.push(vi);
                }
            }
        }
        for (fid, verts) in buckets {
            if verts.is_empty() {
                continue;
            }
            let occt = face_to_occt.get(&ir_id(fid)).and_then(|oid| occt_faces.get(oid)).copied();
            let step = (verts.len() / MAX_SAMPLES_PER_FACE).max(1);
            let mut list = Vec::new();
            for &vi in verts.iter().step_by(step).take(MAX_SAMPLES_PER_FACE) {
                let p = mesh.vertices[vi];
                let mut n = if has_normals { mesh.normals[vi] } else { DVec3::ZERO };
                if !n.is_finite() || n.length_squared() < 1.0e-18 {
                    if let Some(face) = occt {
                        n = face.project(p).1;
                    }
                }
                if !n.is_finite() || n.length_squared() < 1.0e-18 {
                    continue;
                }
                list.push(SurfaceSample {
                    point: vd(p),
                    normal: vd(n.normalize()),
                    u: 0.0,
                    v: 0.0,
                });
            }
            if !list.is_empty() {
                out.insert(fid, list);
            }
        }
        out
    }

    /// Area-weighted centroid and total area per cad-IR face from the mapped display mesh.
    fn build_tess_stats(
        brep: &BRepTopology,
        mesh: Option<&Mesh>,
        tri_faces: &[Option<u64>],
    ) -> HashMap<u64, (f64, Vec3)> {
        let mut out: HashMap<u64, (f64, Vec3)> = HashMap::new();
        let Some(mesh) = mesh else { return out };
        let tri_count = mesh.indices.len() / 3;
        if tri_faces.len() != tri_count || tri_count == 0 {
            return out;
        }
        let valid_faces: HashSet<u64> = brep.faces.iter().map(|f| f.id.0).collect();
        for t in 0..tri_count {
            let Some(fid) = tri_faces[t] else { continue };
            if !valid_faces.contains(&fid) {
                continue;
            }
            let mut pts = [Vec3::ZERO; 3];
            let mut ok = true;
            for (k, &vi) in mesh.indices[t * 3..t * 3 + 3].iter().enumerate() {
                if vi >= mesh.vertices.len() {
                    ok = false;
                    break;
                }
                let p = mesh.vertices[vi];
                if !p.is_finite() {
                    ok = false;
                    break;
                }
                pts[k] = vd(p);
            }
            if !ok {
                continue;
            }
            let area = pts[1].sub(pts[0]).cross(pts[2].sub(pts[0])).norm() * 0.5;
            if !area.is_finite() || area <= 0.0 {
                continue;
            }
            let centroid = Vec3::new(
                (pts[0].x + pts[1].x + pts[2].x) / 3.0,
                (pts[0].y + pts[1].y + pts[2].y) / 3.0,
                (pts[0].z + pts[1].z + pts[2].z) / 3.0,
            );
            let entry = out.entry(fid).or_insert((0.0, Vec3::ZERO));
            let total = entry.0 + area;
            entry.1 = Vec3::new(
                (entry.1.x * entry.0 + centroid.x * area) / total,
                (entry.1.y * entry.0 + centroid.y * area) / total,
                (entry.1.z * entry.0 + centroid.z * area) / total,
            );
            entry.0 = total;
        }
        out
    }

    fn surface_kind(surface: &SurfaceGeometry) -> SurfaceKind {
        match surface {
            SurfaceGeometry::Plane { .. } => SurfaceKind::Plane,
            SurfaceGeometry::Cylinder { .. } => SurfaceKind::Cylinder,
            SurfaceGeometry::Cone { .. } => SurfaceKind::Cone,
            SurfaceGeometry::Sphere { .. } => SurfaceKind::Sphere,
            SurfaceGeometry::Torus { .. } => SurfaceKind::Torus,
            SurfaceGeometry::BSpline(_) => SurfaceKind::BSpline,
            SurfaceGeometry::Other { .. } => SurfaceKind::Other,
        }
    }

    fn analytic_of(surface: &SurfaceGeometry, reversed: bool) -> Option<AnalyticSurface> {
        let sign = if reversed { -1.0 } else { 1.0 };
        match surface {
            SurfaceGeometry::Plane { origin, normal } => {
                let n = v3(normal.0).normalized().map(|n| n.scale(sign))?;
                Some(AnalyticSurface::Plane { origin: v3(origin.0), normal: n })
            }
            SurfaceGeometry::Cylinder { origin, axis, radius } => {
                let a = v3(axis.0).normalized()?;
                Some(AnalyticSurface::Cylinder {
                    axis_origin: v3(origin.0),
                    axis_direction: a.scale(sign),
                    radius: *radius,
                })
            }
            SurfaceGeometry::Sphere { center, radius } => {
                Some(AnalyticSurface::Sphere { center: v3(center.0), radius: *radius })
            }
            SurfaceGeometry::Torus { center, axis, major_radius, minor_radius } => {
                let a = v3(axis.0).normalized()?;
                Some(AnalyticSurface::Torus {
                    center: v3(center.0),
                    axis_direction: a.scale(sign),
                    major_radius: *major_radius,
                    minor_radius: *minor_radius,
                })
            }
            // cad-IR stores the placement origin of a cone without its reference
            // radius; the apex is not recoverable here, so no analytic cone is
            // claimed (the surface kind is still reported).
            SurfaceGeometry::Cone { .. } | SurfaceGeometry::BSpline(_) | SurfaceGeometry::Other { .. } => None,
        }
    }

    fn surface_origin(face: &BRepFace) -> Vec3 {
        match &face.surface {
            SurfaceGeometry::Plane { origin, .. }
            | SurfaceGeometry::Cylinder { origin, .. }
            | SurfaceGeometry::Cone { origin, .. } => v3(origin.0),
            SurfaceGeometry::Sphere { center, .. } | SurfaceGeometry::Torus { center, .. } => v3(center.0),
            SurfaceGeometry::BSpline(_) | SurfaceGeometry::Other { .. } => Vec3::ZERO,
        }
    }

    /// Outward normal derived from the analytic descriptor (fallback when OCCT
    /// cannot project the face).
    fn surface_normal(&self, face: &BRepFace, point: Vec3, reversed: bool) -> Vec3 {
        let sign = if reversed { -1.0 } else { 1.0 };
        let n = match &face.surface {
            SurfaceGeometry::Plane { normal, .. } => v3(normal.0).normalized().map(|n| n.scale(sign)),
            SurfaceGeometry::Cylinder { origin, axis, .. } => {
                let a = v3(axis.0).normalized();
                let o = v3(origin.0);
                a.and_then(|a| {
                    let rel = point.sub(o);
                    let radial = rel.sub(a.scale(rel.dot(a)));
                    radial.normalized()
                })
            }
            SurfaceGeometry::Sphere { center, .. } => point.sub(v3(center.0)).normalized(),
            SurfaceGeometry::Torus { center, axis, major_radius, .. } => {
                let a = v3(axis.0).normalized();
                let c = v3(center.0);
                a.and_then(|a| {
                    let rel = point.sub(c);
                    let axial = a.scale(rel.dot(a));
                    let ring = c.add(axial);
                    let radial = point.sub(ring).sub(a.scale(point.sub(ring).dot(a)));
                    let center_of_tube = ring.add(radial.normalized()?.scale(*major_radius));
                    point.sub(center_of_tube).normalized()
                })
            }
            _ => None,
        };
        n.unwrap_or(Vec3::Z)
    }

    fn face_properties_impl(&self, id: TopologyId) -> Option<FaceProperties> {
        let face = self.brep.faces.get(*self.face_pos.get(&id.0)?)?;
        let occt = self.occt_face(&face.id);
        let surface_kind = Self::surface_kind(&face.surface);
        let reversed = matches!(face.orientation, Orientation::Reversed | Orientation::Internal);
        let mut analytic = Self::analytic_of(&face.surface, reversed);
        let (area, centroid, normal) = match occt {
            Some(f) => {
                let center = f.center();
                let (p, n) = f.project(center);
                let centroid = vd(p);
                let mut normal = vd(n);
                if normal.normalized().is_none() {
                    normal = self.surface_normal(face, centroid, reversed);
                }
                (f.area(), centroid, normal.normalized().unwrap_or(Vec3::Z))
            }
            None => {
                // No restored exact solid: approximate the trimmed area/centroid from the
                // mapped viewport tessellation; fall back to the surface origin if unmapped.
                let (tri_area, tri_centroid) = self
                    .tess
                    .get(&face.id.0)
                    .copied()
                    .unwrap_or((0.0, Self::surface_origin(face)));
                let centroid = if tri_area > 0.0 { tri_centroid } else { Self::surface_origin(face) };
                let normal = self.surface_normal(face, centroid, reversed);
                (tri_area, centroid, normal.normalized().unwrap_or(Vec3::Z))
            }
        };
        // Keep the analytic plane normal consistent with the true outward normal.
        if let Some(AnalyticSurface::Plane { normal: ref mut plane_normal, .. }) = analytic {
            *plane_normal = normal;
        }
        Some(FaceProperties {
            id,
            area,
            centroid,
            normal,
            surface_kind,
            analytic,
            reversed,
            tolerance: face.tolerance,
        })
    }

    fn edge_properties_impl(&self, id: TopologyId) -> Option<EdgeProperties> {
        let edge = self.brep.edges.get(*self.edge_pos.get(&id.0)?)?;
        let occt = self.occt_edge(&edge.id);
        let (curve_kind, radius) = match &edge.curve {
            CurveGeometry::Line { .. } => (CurveKind::Line, None),
            CurveGeometry::Circle { radius, .. } => (CurveKind::Circle, Some(*radius)),
            CurveGeometry::Ellipse { .. } => (CurveKind::Ellipse, None),
            CurveGeometry::BSpline(_) => (CurveKind::BSpline, None),
            CurveGeometry::Other { .. } => (CurveKind::Other, None),
        };
        let adjacent = self.edge_faces.get(&id.0).cloned().unwrap_or_default();
        let (length, _endpoints, mid, tangent) = match occt {
            Some(e) => {
                let segs = e.approximation_segments(cadrum::Tessellation {
                    deflection_linear: 0.002,
                    deflection_angular: 0.08,
                    relative_linear: true,
                });
                let length: f64 = segs.windows(2).map(|w| (w[1] - w[0]).length()).sum();
                let a = vd(e.start_point());
                let b = vd(e.end_point());
                let m = vd((e.start_point() + e.end_point()) * 0.5);
                let (closest, t) = e.project(dv(m));
                let mid = vd(closest);
                (length, Some((a, b)), Some(mid), vd(t))
            }
            None => {
                let range = edge.range;
                let length = match &edge.curve {
                    CurveGeometry::Line { direction, .. } => {
                        let d = v3(direction.0).norm();
                        if d.is_finite() { (range.end - range.start).abs() * d } else { 0.0 }
                    }
                    CurveGeometry::Circle { radius, .. } if range.is_valid() => {
                        radius * (range.end - range.start).abs()
                    }
                    _ => 0.0,
                };
                let a = Self::curve_point(&edge.curve, range.start);
                let b = Self::curve_point(&edge.curve, range.end);
                let mid = a.zip(b).map(|(a, b)| a.add(b).scale(0.5));
                let t = a.zip(b).map(|(a, b)| b.sub(a).normalized()).flatten().unwrap_or(Vec3::ZERO);
                (length, a.zip(b), mid, t)
            }
        };
        let dihedral = self.compute_dihedral(&adjacent, mid, tangent);
        Some(EdgeProperties {
            id,
            length,
            dihedral,
            curve_kind,
            radius,
            adjacent_faces: adjacent,
            tolerance: edge.tolerance,
        })
    }

    fn curve_point(curve: &CurveGeometry, t: f64) -> Option<Vec3> {
        match curve {
            CurveGeometry::Line { origin, direction } => {
                Some(v3(origin.0).add(v3(direction.0).scale(t)))
            }
            CurveGeometry::Circle { center, axis, radius, ref_dir } => {
                let n = v3(axis.0).normalized()?;
                let x = ref_dir
                    .and_then(|r| v3(r.0).normalized())
                    .or_else(|| {
                        let helper = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
                        n.cross(helper).normalized()
                    })?;
                let y = n.cross(x);
                Some(v3(center.0).add(x.scale(radius * t.cos())).add(y.scale(radius * t.sin())))
            }
            _ => None,
        }
    }

    /// Convex / concave / smooth classification from the two adjacent face normals
    /// and an inside/outside test of the chord between points on both faces near
    /// the edge (convex edges have the chord inside the material).
    fn compute_dihedral(&self, adjacent: &[TopologyId], mid: Option<Vec3>, tangent: Vec3) -> DihedralKind {
        if adjacent.len() != 2 || self.solids.is_empty() {
            return DihedralKind::Unknown;
        }
        let (Some(mid), Some(t)) = (mid, tangent.normalized()) else { return DihedralKind::Unknown };
        let (Some(pa), Some(pb)) = (
            self.face_properties_impl(adjacent[0]),
            self.face_properties_impl(adjacent[1]),
        ) else {
            return DihedralKind::Unknown;
        };
        let (Some(na), Some(nb)) = (pa.normal.normalized(), pb.normal.normalized()) else {
            return DihedralKind::Unknown;
        };
        let dot = na.dot(nb);
        if dot > 0.9999 {
            return DihedralKind::Smooth;
        }
        if dot < -0.9999 {
            return DihedralKind::Unknown;
        }
        let (Some(face_a), Some(face_b)) = (
            self.face_pos.get(&adjacent[0].0).and_then(|i| self.brep.faces.get(*i)),
            self.face_pos.get(&adjacent[1].0).and_then(|i| self.brep.faces.get(*i)),
        ) else {
            return DihedralKind::Unknown;
        };
        let (Some(oa), Some(ob)) = (self.occt_face(&face_a.id), self.occt_face(&face_b.id)) else {
            return DihedralKind::Unknown;
        };
        let eps = self.hit_tolerance * 4.0;
        let point_on = |face: &Face, n: Vec3| -> Option<Vec3> {
            let dir = t.cross(n).normalized()?;
            for s in [1.0, -1.0] {
                let p = mid.add(dir.scale(eps * s));
                let (q, _) = face.project(dv(p));
                if (q - dv(p)).length() <= eps * 0.25 {
                    return Some(p);
                }
            }
            None
        };
        let (Some(qa), Some(qb)) = (point_on(oa, na), point_on(ob, nb)) else {
            return DihedralKind::Unknown;
        };
        let chord_mid = qa.add(qb).scale(0.5);
        if self.contains_point(chord_mid) {
            DihedralKind::Convex
        } else {
            DihedralKind::Concave
        }
    }

    fn point_on_trimmed_face(&self, id: TopologyId, p: Vec3) -> bool {
        let Some(face) = self.face_pos.get(&id.0).and_then(|i| self.brep.faces.get(*i)) else {
            return false;
        };
        let Some(f) = self.occt_face(&face.id) else { return false };
        let (q, _) = f.project(dv(p));
        (q - dv(p)).length() <= self.hit_tolerance
    }
}

impl<'a> BrepQuery for DfmBrep<'a> {
    fn face_ids(&self) -> &[TopologyId] {
        &self.face_ids
    }

    fn edge_ids(&self) -> &[TopologyId] {
        &self.edge_ids
    }

    fn vertex_ids(&self) -> &[TopologyId] {
        &self.vertex_ids
    }

    fn face_properties(&self, id: TopologyId) -> Option<FaceProperties> {
        self.face_properties_impl(id)
    }

    fn edge_properties(&self, id: TopologyId) -> Option<EdgeProperties> {
        self.edge_properties_impl(id)
    }

    fn face_neighbors(&self, id: TopologyId) -> Vec<TopologyId> {
        self.neighbors.get(&id.0).cloned().unwrap_or_default()
    }

    fn shared_edges(&self, a: TopologyId, b: TopologyId) -> Vec<TopologyId> {
        self.shared_edges
            .get(&(a.0.min(b.0), a.0.max(b.0)))
            .cloned()
            .unwrap_or_default()
    }

    fn sample_face(&self, id: TopologyId) -> Vec<SurfaceSample> {
        if let Some(list) = self.samples.get(&id.0) {
            if !list.is_empty() {
                return list.clone();
            }
        }
        match self.face_properties_impl(id) {
            Some(props) => vec![SurfaceSample {
                point: props.centroid,
                normal: props.normal,
                u: 0.0,
                v: 0.0,
            }],
            None => Vec::new(),
        }
    }

    fn cast_ray(&self, origin: Vec3, dir: Vec3, max_distance: f64) -> Vec<RayHit> {
        let Some(d) = dir.normalized() else { return Vec::new() };
        if !origin.is_finite() || !max_distance.is_finite() || max_distance <= 0.0 {
            return Vec::new();
        }
        let mut hits: Vec<RayHit> = Vec::new();
        let mut add_hit = |t: f64, id: TopologyId| {
            if t > 1.0e-9 && t <= max_distance {
                let p = origin.add(d.scale(t));
                if self.point_on_trimmed_face(id, p) {
                    if !hits.iter().any(|h| h.face == id && (h.distance - t).abs() <= 1.0e-7) {
                        hits.push(RayHit { distance: t, face: id });
                    }
                }
            }
        };
        for face in &self.brep.faces {
            let id = TopologyId(face.id.0);
            match &face.surface {
                SurfaceGeometry::Plane { origin: o, normal: n } => {
                    let n = v3(n.0);
                    let denom = d.dot(n);
                    if denom.abs() > 1.0e-12 {
                        let t = v3(o.0).sub(origin).dot(n) / denom;
                        add_hit(t, id);
                    }
                }
                SurfaceGeometry::Sphere { center, radius } => {
                    let oc = origin.sub(v3(center.0));
                    let b = oc.dot(d);
                    let c = oc.dot(oc) - radius * radius;
                    let disc = b * b - c;
                    if disc >= 0.0 {
                        let root = disc.sqrt();
                        add_hit(-b - root, id);
                        add_hit(-b + root, id);
                    }
                }
                SurfaceGeometry::Cylinder { origin: o, axis, radius } => {
                    let Some(a) = v3(axis.0).normalized() else { continue };
                    let oc = origin.sub(v3(o.0));
                    let oc_perp = oc.sub(a.scale(oc.dot(a)));
                    let d_perp = d.sub(a.scale(d.dot(a)));
                    let qa = d_perp.dot(d_perp);
                    if qa < 1.0e-14 {
                        continue;
                    }
                    let qb = 2.0 * oc_perp.dot(d_perp);
                    let qc = oc_perp.dot(oc_perp) - radius * radius;
                    let disc = qb * qb - 4.0 * qa * qc;
                    if disc >= 0.0 {
                        let root = disc.sqrt();
                        add_hit((-qb - root) / (2.0 * qa), id);
                        add_hit((-qb + root) / (2.0 * qa), id);
                    }
                }
                // Cones, tori and B-spline surfaces are not intersected
                // analytically; rays report no hit on them (documented gap).
                _ => {}
            }
        }
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        hits
    }

    fn contains_point(&self, p: Vec3) -> bool {
        if !p.is_finite() || self.solids.is_empty() {
            return false;
        }
        let point = dv(p);
        self.solids.iter().any(|solid| solid.contains(point))
    }

    fn point_to_face_distance(&self, p: Vec3, face: TopologyId) -> Option<f64> {
        let brep_face = self.face_pos.get(&face.0).and_then(|i| self.brep.faces.get(*i))?;
        let occt = self.occt_face(&brep_face.id)?;
        let (q, _) = occt.project(dv(p));
        Some((q - dv(p)).length())
    }

    fn bounding_box(&self) -> Option<Aabb> {
        self.bbox
    }

    fn edge_adjacent_faces(&self, id: TopologyId) -> Option<Vec<TopologyId>> {
        self.edge_faces.get(&id.0).cloned()
    }

    fn edge_endpoints(&self, id: TopologyId) -> Option<(Vec3, Vec3)> {
        let edge = self.brep.edges.get(*self.edge_pos.get(&id.0)?)?;
        if let Some(e) = self.occt_edge(&edge.id) {
            return Some((vd(e.start_point()), vd(e.end_point())));
        }
        let a = Self::curve_point(&edge.curve, edge.range.start)?;
        let b = Self::curve_point(&edge.curve, edge.range.end)?;
        Some((a, b))
    }
}

// ===========================================================================
// 7.1 Feature adapter: Quiddity recognised features -> dfm_rs::FeatureProvider
// ===========================================================================

/// Adapter holding the DFM feature list converted from Drafton's Quiddity results.
pub struct DfmFeatures {
    pub features: Vec<ManufacturingFeature>,
}

impl FeatureProvider for DfmFeatures {
    fn features(&self) -> &[ManufacturingFeature] {
        &self.features
    }
}

/// Map a Quiddity feature family string to a DFM feature kind.
pub fn feature_kind_of_family(family: &str) -> FeatureKind {
    let family = family.to_ascii_lowercase();
    let has = |needle: &str| family.contains(needle);
    if has("hole") || has("bore") || has("countersink") || has("counterbore") {
        FeatureKind::Hole
    } else if has("slot") || has("channel") || has("notch") {
        FeatureKind::Slot
    } else if has("pocket") || has("recess") || has("passage") || has("cylindrical_seat") {
        FeatureKind::Pocket
    } else if has("void") || has("cavity") {
        FeatureKind::Cavity
    } else if has("chamfer") {
        FeatureKind::Chamfer
    } else if has("bend") {
        FeatureKind::Bend
    } else if has("groove") {
        FeatureKind::Groove
    } else if has("fillet") {
        FeatureKind::Fillet
    } else if has("boss") || has("protrusion") || has("shaft") || has("step") || has("turned") {
        FeatureKind::Boss
    } else if has("round") {
        FeatureKind::Fillet
    } else if has("wall") || has("web") || has("rib") {
        FeatureKind::ThinWall
    } else {
        FeatureKind::Other
    }
}

/// Convert a Quiddity `parameters` JSON record to DFM attribute values.
/// Only scalar fields are transferred; nested objects/arrays stay in the original record.
pub fn attribute_map_from_json(value: &serde_json::Value) -> BTreeMap<String, AttributeValue> {
    let mut out = BTreeMap::new();
    let Some(object) = value.as_object() else { return out };
    for (key, item) in object {
        let converted = match item {
            serde_json::Value::Bool(b) => Some(AttributeValue::Bool(*b)),
            serde_json::Value::Number(n) => {
                if let Some(i) = n.as_i64() {
                    Some(AttributeValue::Int(i))
                } else {
                    n.as_f64().filter(|f| f.is_finite()).map(AttributeValue::Float)
                }
            }
            serde_json::Value::String(s) => Some(AttributeValue::String(s.clone())),
            _ => None,
        };
        if let Some(converted) = converted {
            out.insert(key.clone(), converted);
        }
    }
    out
}

// ===========================================================================
// Findings, results, state
// ===========================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DfmOverlay {
    None,
    Severity,
    Thickness,
    Draft,
    Undercut,
    ToolAccess,
}

impl DfmOverlay {
    pub fn label(self) -> &'static str {
        match self {
            Self::None => "无着色",
            Self::Severity => "严重等级",
            Self::Thickness => "壁厚",
            Self::Draft => "拔模角",
            Self::Undercut => "倒扣区",
            Self::ToolAccess => "可达性",
        }
    }
}

/// One displayable finding: a rule violation or a process-level check finding.
#[derive(Clone, Debug)]
pub struct DfmFindingRow {
    pub severity: Severity,
    pub rule_based: bool,
    pub title: String,
    pub attribute: String,
    pub measured: Option<AttributeValue>,
    pub threshold: Option<AttributeValue>,
    pub unit: String,
    pub message: String,
    pub suggestion: String,
    pub source: String,
    pub face_ids: Vec<u64>,
    pub edge_ids: Vec<u64>,
    pub feature_ids: Vec<String>,
    pub risk_hint: bool,
}

/// Per-face geometry summary exported in reports so measurements can be matched to
/// other tools (e.g. the reference Palmetto engine) by outward normal and area.
#[derive(Clone, Debug)]
pub struct DfmFaceInfo {
    pub id: u64,
    pub area: f64,
    pub centroid: [f64; 3],
    pub normal: [f64; 3],
    pub surface_kind: SurfaceKind,
}

/// Cached analysis of one cad-IR geometry definition (shared by every placed instance).
#[derive(Clone)]
pub struct DfmGeometryResult {
    pub geometry_id: cad_ir::GeometryId,
    pub model_indices: Vec<usize>,
    pub signature: String,
    pub face_count: usize,
    pub occt_face_count: usize,
    pub faces: Vec<DfmFaceInfo>,
    pub features: Vec<ManufacturingFeature>,
    pub analysis: ProcessAnalysis,
    pub rows: Vec<DfmFindingRow>,
    pub notes: Vec<String>,
}

impl DfmGeometryResult {
    pub fn error_count(&self) -> usize {
        self.rows.iter().filter(|r| r.severity == Severity::Error).count()
    }
    pub fn warning_count(&self) -> usize {
        self.rows.iter().filter(|r| r.severity == Severity::Warning).count()
    }
    pub fn info_count(&self) -> usize {
        self.rows.iter().filter(|r| r.severity == Severity::Info).count()
    }
}

/// Aggregate the deterministic manufacturing-type candidates emitted by
/// DFM-rs' verified sheet-metal region graph across all geometry definitions.
/// This is explicitly a geometric inference, never an AI process prediction.
pub fn dfm_manufacturing_candidate_summary(results: &[DfmGeometryResult]) -> Option<String> {
    let mut sheet = 0usize;
    let mut hybrid = 0usize;
    let mut machining = 0usize;
    let mut undetermined = 0usize;
    let mut thicknesses: Vec<f64> = Vec::new();
    let mut verified_bends: Vec<f64> = Vec::new();
    for result in results {
        let metrics = &result.analysis.metrics;
        let kind = metrics.get("process:sheet_metal:candidate_kind").copied().map(|v| v as i32);
        match kind {
            Some(1) => sheet += 1,
            Some(2) => machining += 1,
            Some(3) => hybrid += 1,
            Some(0) => undetermined += 1,
            _ => {
                let note = result.analysis.notes.iter()
                    .find(|note| note.contains("制造类型候选（确定性几何推断"));
                match note {
                    Some(note) if note.contains("SheetMetal") => sheet += 1,
                    Some(note) if note.contains("Hybrid") => hybrid += 1,
                    Some(note) if note.contains("Machining") => machining += 1,
                    Some(_) => undetermined += 1,
                    None => {}
                }
            }
        }
        if let Some(value) = metrics.get("process:sheet_metal:measured_thickness_mm") {
            thicknesses.push(*value);
        }
        if let Some(value) = metrics.get("process:sheet_metal:verified_bend_count") {
            verified_bends.push(*value);
        }
    }
    thicknesses.sort_by(|a, b| a.total_cmp(b));
    verified_bends.sort_by(|a, b| a.total_cmp(b));
    let median = |values: &[f64]| -> Option<f64> {
        if values.is_empty() {
            None
        } else {
            Some(values[values.len() / 2])
        }
    };
    if sheet + hybrid + machining + undetermined == 0 {
        return None;
    }
    let verdict = if sheet + hybrid > 0 {
        "钣金"
    } else if machining > 0 {
        "机加工"
    } else {
        "证据不足"
    };
    let mut parts = vec![format!(
        "确定性制造类型候选：{verdict}（钣金 {sheet}、混合 {hybrid}、机加工 {machining}、证据不足 {undetermined} 个几何；非 AI 预测）"
    )];
    if let Some(median_t) = median(&thicknesses) {
        let min_t = thicknesses[0];
        let max_t = *thicknesses.last().unwrap();
        if (max_t - min_t).abs() <= 0.001 {
            parts.push(format!("实测板厚 {median_t:.3} mm"));
        } else {
            parts.push(format!(
                "实测板厚 {median_t:.3} mm（中位；范围 {min_t:.3}～{max_t:.3} mm）"
            ));
        }
    }
    let bend_total: f64 = verified_bends.iter().sum();
    if bend_total > 0.0 {
        let bend_median = median(&verified_bends).unwrap_or(0.0);
        parts.push(format!(
            "验证折弯合计 {bend_total:.0} 处（中位 {bend_median:.0} 处/几何）"
        ));
    }
    Some(parts.join("；"))
}

fn attr_text(value: &Option<AttributeValue>) -> String {
    match value {
        None => "—".to_string(),
        Some(AttributeValue::Bool(b)) => b.to_string(),
        Some(AttributeValue::Int(i)) => i.to_string(),
        Some(AttributeValue::Float(f)) => {
            if f.abs() >= 1000.0 {
                format!("{f:.1}")
            } else {
                let text = format!("{f:.3}");
                text.trim_end_matches('0').trim_end_matches('.').to_string()
            }
        }
        Some(AttributeValue::String(s)) => s.clone(),
    }
}

fn attr_number(value: &AttributeValue) -> Option<f64> {
    match value {
        AttributeValue::Int(i) => Some(*i as f64),
        AttributeValue::Float(f) => Some(*f),
        _ => None,
    }
}

fn split_refs(refs: &[EntityRef]) -> (Vec<u64>, Vec<u64>, Vec<String>) {
    let mut faces = Vec::new();
    let mut edges = Vec::new();
    let mut features = Vec::new();
    for r in refs {
        match r.kind {
            EntityKind::Face => faces.push(r.id),
            EntityKind::Edge => edges.push(r.id),
            EntityKind::Feature => {
                if let Some(id) = &r.feature_id {
                    features.push(id.0.clone());
                }
            }
            EntityKind::Vertex => {}
        }
    }
    (faces, edges, features)
}

fn severity_rank(severity: Severity) -> u8 {
    match severity {
        Severity::Error => 0,
        Severity::Warning => 1,
        Severity::Info => 2,
    }
}

fn build_rows(analysis: &ProcessAnalysis) -> Vec<DfmFindingRow> {
    let mut rows = Vec::new();
    for violation in &analysis.report.violations {
        let (face_ids, edge_ids, feature_ids) = split_refs(&violation.entity_refs);
        rows.push(DfmFindingRow {
            severity: violation.severity,
            rule_based: true,
            title: format!("{} · {}", violation.rule_name, violation.rule_id),
            attribute: violation.attribute.clone(),
            measured: violation.measured.clone(),
            threshold: violation.threshold.clone(),
            unit: violation.unit.clone(),
            message: violation.message.clone(),
            suggestion: violation.suggestion.clone(),
            source: violation.source.clone(),
            face_ids,
            edge_ids,
            feature_ids,
            risk_hint: false,
        });
    }
    for finding in &analysis.findings {
        let (face_ids, edge_ids, feature_ids) = split_refs(&finding.entity_refs);
        rows.push(DfmFindingRow {
            severity: finding.severity,
            rule_based: false,
            title: format!("工艺检查 · {}", finding.check),
            attribute: finding.attribute.clone(),
            measured: finding.measured.clone(),
            threshold: finding.threshold.clone(),
            unit: finding.unit.clone(),
            message: finding.message.clone(),
            suggestion: finding.suggestion.clone(),
            source: finding.source.clone(),
            face_ids,
            edge_ids,
            feature_ids,
            risk_hint: finding.risk_hint,
        });
    }
    rows.sort_by(|a, b| {
        severity_rank(a.severity)
            .cmp(&severity_rank(b.severity))
            .then_with(|| b.rule_based.cmp(&a.rule_based))
            .then_with(|| a.title.cmp(&b.title))
    });
    rows
}

/// DFM analysis state attached to the Drafton application.
pub struct DfmState {
    pub process: ManufacturingProcess,
    pub rule_mode: RuleMode,
    pub additive_process: AdditiveProcess,
    pub material: String,
    pub equipment: String,
    pub tool_enabled: bool,
    pub tool_diameter: f64,
    pub flute_length: f64,
    pub shank_diameter: f64,
    pub shank_length: f64,
    pub max_overhang: f64,
    pub draft_dir: [f64; 3],
    pub build_dir: [f64; 3],
    pub max_search_distance: f64,
    pub deep_hole_ratio: f64,
    pub min_hole_edge_distance: f64,
    pub min_bend_radius_ratio: f64,
    pub narrow_width: f64,
    pub deep_ratio: f64,
    pub orientation_samples: usize,
    /// Active rule pack. `None` = bundled pack resolved from `rule_mode`.
    pub rule_set: Option<RuleSet>,
    /// `true` when `rule_set` was imported from disk (kept across rule-mode changes).
    pub rule_set_imported: bool,
    /// Rules disabled in the rule manager (removed from the context rule set only).
    pub disabled_rules: HashSet<String>,
    pub rule_filter_process: bool,
    pub rule_search: String,
    pub results: Vec<DfmGeometryResult>,
    /// Selected finding: (result index, row index).
    pub selected: Option<(usize, usize)>,
    pub overlay: DfmOverlay,
    /// Per-model overlay colours: model index -> triangle index -> sRGB colour.
    pub triangle_colors: HashMap<usize, HashMap<usize, [f32; 3]>>,
    pub show_window: bool,
    pub status: String,
    pub notes: Vec<String>,
    pub rule_status: String,
    pub report_status: String,
    pub last_signature: String,
    pub last_elapsed_ms: u128,
}

impl Default for DfmState {
    fn default() -> Self {
        let process_config = dfm_rs::ProcessConfig::default();
        Self {
            process: ManufacturingProcess::CncMachining,
            rule_mode: RuleMode::IndustrialCorrected,
            additive_process: AdditiveProcess::Fdm,
            material: String::new(),
            equipment: String::new(),
            tool_enabled: false,
            tool_diameter: 6.0,
            flute_length: 25.0,
            shank_diameter: 6.0,
            shank_length: 45.0,
            max_overhang: 1.0,
            draft_dir: [0.0, 0.0, 1.0],
            build_dir: [0.0, 0.0, 1.0],
            max_search_distance: 50.0,
            deep_hole_ratio: process_config.deep_hole_ratio,
            min_hole_edge_distance: process_config.min_hole_edge_distance,
            min_bend_radius_ratio: process_config.min_bend_radius_ratio,
            narrow_width: process_config.narrow_width,
            deep_ratio: process_config.deep_ratio,
            orientation_samples: process_config.orientation_samples,
            rule_set: None,
            rule_set_imported: false,
            disabled_rules: HashSet::new(),
            rule_filter_process: true,
            rule_search: String::new(),
            results: Vec::new(),
            selected: None,
            overlay: DfmOverlay::None,
            triangle_colors: HashMap::new(),
            show_window: false,
            status: "尚未执行 DFM 分析".to_string(),
            notes: Vec::new(),
            rule_status: String::new(),
            report_status: String::new(),
            last_signature: String::new(),
            last_elapsed_ms: 0,
        }
    }
}

impl DfmState {
    pub fn process_label(process: ManufacturingProcess) -> &'static str {
        match process {
            ManufacturingProcess::CncMachining => "CNC 加工",
            ManufacturingProcess::InjectionMolding => "注塑成型",
            ManufacturingProcess::SheetMetal => "钣金",
            ManufacturingProcess::AdditiveManufacturing => "增材制造",
            ManufacturingProcess::InvestmentCasting => "熔模铸造",
        }
    }

    /// Short caption used on the ribbon button (the window keeps `process_label`).
    pub fn process_ribbon_label(process: ManufacturingProcess) -> &'static str {
        match process {
            ManufacturingProcess::CncMachining => "加工",
            ManufacturingProcess::InjectionMolding => "注塑",
            ManufacturingProcess::SheetMetal => "钣金",
            ManufacturingProcess::AdditiveManufacturing => "增材制造",
            ManufacturingProcess::InvestmentCasting => "熔模",
        }
    }

    pub fn rule_mode_label(mode: RuleMode) -> &'static str {
        match mode {
            RuleMode::PalmettoCompatible => "Palmetto 原版兼容",
            RuleMode::IndustrialCorrected => "工业修正",
            RuleMode::Custom => "自定义规则包",
        }
    }

    pub fn additive_label(process: AdditiveProcess) -> &'static str {
        match process {
            AdditiveProcess::Fdm => "FDM",
            AdditiveProcess::Sla => "SLA",
            AdditiveProcess::Sls => "SLS",
            AdditiveProcess::Mjf => "MJF",
            AdditiveProcess::Dmls => "DMLS",
        }
    }

    pub const PROCESSES: [ManufacturingProcess; 5] = [
        ManufacturingProcess::CncMachining,
        ManufacturingProcess::InjectionMolding,
        ManufacturingProcess::SheetMetal,
        ManufacturingProcess::AdditiveManufacturing,
        ManufacturingProcess::InvestmentCasting,
    ];
    pub const RULE_MODES: [RuleMode; 3] = [
        RuleMode::PalmettoCompatible,
        RuleMode::IndustrialCorrected,
        RuleMode::Custom,
    ];
    pub const ADDITIVE_PROCESSES: [AdditiveProcess; 5] = [
        AdditiveProcess::Fdm,
        AdditiveProcess::Sla,
        AdditiveProcess::Sls,
        AdditiveProcess::Mjf,
        AdditiveProcess::Dmls,
    ];

    /// Analysis context without any rule-set override (used to resolve bundled packs).
    pub fn base_context(&self) -> Result<AnalysisContext, String> {
        let mut ctx = AnalysisContext::for_process(self.process);
        ctx.rule_mode = self.rule_mode;
        ctx.material = non_empty(&self.material);
        ctx.equipment = non_empty(&self.equipment);
        ctx.tool = self.tool_enabled.then(|| ToolConfig {
            tool_diameter: self.tool_diameter,
            flute_length: self.flute_length,
            shank_diameter: self.shank_diameter,
            shank_length: self.shank_length,
            max_overhang: self.max_overhang,
        });
        ctx.draft_direction = Vec3::new(self.draft_dir[0], self.draft_dir[1], self.draft_dir[2]);
        ctx.build_direction = Vec3::new(self.build_dir[0], self.build_dir[1], self.build_dir[2]);
        ctx.additive_process = self.additive_process;
        ctx.units = LengthUnit::Millimeter;
        ctx.max_search_distance = self.max_search_distance;
        ctx.process_config = dfm_rs::ProcessConfig {
            deep_hole_ratio: self.deep_hole_ratio,
            min_hole_edge_distance: self.min_hole_edge_distance,
            min_bend_radius_ratio: self.min_bend_radius_ratio,
            narrow_width: self.narrow_width,
            deep_ratio: self.deep_ratio,
            orientation_samples: self.orientation_samples,
        };
        ctx.rule_set = None;
        ctx.validate()?;
        Ok(ctx)
    }

    /// Resolve the full active rule pack (imported pack, edited pack, or bundled by mode).
    pub fn active_rule_set(&self) -> Result<RuleSet, String> {
        if let Some(set) = &self.rule_set {
            return Ok(set.clone());
        }
        let ctx = self.base_context()?;
        rules::resolve_rule_set(&ctx).map_err(|e| e.to_string())
    }

    /// Full analysis context including the filtered rule set.
    pub fn build_context(&self) -> Result<AnalysisContext, String> {
        if self.rule_mode == RuleMode::Custom && self.rule_set.is_none() {
            return Err("规则模式“自定义”需要先导入 JSON/CSV 规则包，或切换规则模式".into());
        }
        let mut ctx = self.base_context()?;
        ctx.rule_set = match (&self.rule_set, self.disabled_rules.is_empty()) {
            (Some(set), true) => Some(set.clone()),
            (Some(set), false) => {
                let mut filtered = set.clone();
                filtered.rules.retain(|rule| !self.disabled_rules.contains(&rule.rule_id));
                Some(filtered)
            }
            (None, true) => None,
            (None, false) => {
                let mut filtered = self.active_rule_set()?;
                filtered.rules.retain(|rule| !self.disabled_rules.contains(&rule.rule_id));
                Some(filtered)
            }
        };
        Ok(ctx)
    }

    pub fn selected_result(&self) -> Option<&DfmGeometryResult> {
        self.selected
            .and_then(|(ri, _)| self.results.get(ri))
            .or_else(|| self.results.first())
    }

    pub fn total_rows(&self) -> usize {
        self.results.iter().map(|r| r.rows.len()).sum()
    }
}

fn non_empty(text: &str) -> Option<String> {
    let trimmed = text.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_string())
}

fn severity_label(severity: Severity) -> &'static str {
    match severity {
        Severity::Error => "错误",
        Severity::Warning => "警告",
        Severity::Info => "提示",
    }
}

fn severity_color(severity: Severity) -> egui::Color32 {
    match severity {
        Severity::Error => egui::Color32::from_rgb(232, 84, 72),
        Severity::Warning => egui::Color32::from_rgb(240, 168, 56),
        Severity::Info => egui::Color32::from_rgb(96, 160, 232),
    }
}

fn severity_srgb(severity: Severity) -> [f32; 3] {
    match severity {
        Severity::Error => [0.90, 0.26, 0.20],
        Severity::Warning => [0.95, 0.65, 0.15],
        Severity::Info => [0.30, 0.60, 0.95],
    }
}

fn status_label(status: CheckStatus) -> &'static str {
    match status {
        CheckStatus::Violation => "违规",
        CheckStatus::Passed => "通过",
        CheckStatus::MissingAttribute => "缺失属性",
        CheckStatus::NotApplicable => "不适用",
        CheckStatus::MeasurementFailed => "测量失败",
        CheckStatus::Skipped => "跳过",
    }
}

fn thickness_color(value: f64) -> [f32; 3] {
    if value < 1.0 {
        [0.86, 0.18, 0.16]
    } else if value < 2.0 {
        [0.95, 0.46, 0.16]
    } else if value < 3.0 {
        [0.95, 0.80, 0.22]
    } else if value < 5.0 {
        [0.56, 0.80, 0.32]
    } else if value < 10.0 {
        [0.26, 0.66, 0.86]
    } else {
        [0.20, 0.42, 0.80]
    }
}

fn draft_color(value: f64) -> [f32; 3] {
    if value < 0.0 {
        [0.86, 0.18, 0.16]
    } else if value < 1.0 {
        [0.95, 0.52, 0.16]
    } else if value < 3.0 {
        [0.95, 0.82, 0.26]
    } else {
        [0.36, 0.76, 0.42]
    }
}

fn ok_color(value: bool) -> [f32; 3] {
    if value {
        [0.36, 0.76, 0.42]
    } else {
        [0.86, 0.18, 0.16]
    }
}

/// Triangle → cad-IR face id mapping for one viewport model.
/// Uses the Hybrid source-mesh `triangle_face_map` when the viewport mesh comes from
/// the source mesh, otherwise maps OCCT TShape face ids back through `occt_face_ids`.
/// 轻量精确几何放置信息：仅保留三角面映射所需的身份表与标志，
/// 不克隆 OCCT 实体（克隆 `Solid` 会破坏 TShape ID 身份）。可供后台线程安全共享。
#[derive(Clone, Debug)]
pub struct DfmExactPlacement {
    pub geometry_id: cad_ir::GeometryId,
    pub viewport_uses_occt_face_ids: bool,
    pub viewport_uses_source_mesh: bool,
    pub unit_scale_to_mm: Option<f64>,
    pub occt_face_ids: HashMap<IrTopologyId, u64>,
}

impl DfmExactPlacement {
    pub fn from_consumed(exact: &cad_ir_consumer::ConsumedExactGeometry) -> Self {
        Self {
            geometry_id: exact.geometry_id,
            viewport_uses_occt_face_ids: exact.viewport_uses_occt_face_ids,
            viewport_uses_source_mesh: exact.viewport_uses_source_mesh,
            unit_scale_to_mm: exact.unit_scale_to_mm,
            occt_face_ids: exact.occt_face_ids.clone(),
        }
    }

    pub fn source_face_from_occt(&self, id: u64) -> Option<IrTopologyId> {
        let mut candidates = self.occt_face_ids.iter().filter_map(|(source, target)| (*target == id).then_some(*source));
        let first = candidates.next()?;
        candidates.next().is_none().then_some(first)
    }
}

pub fn triangle_cad_face_ids(
    document: Option<&cad_ir::Document>,
    exact: Option<&cad_ir_consumer::ConsumedExactGeometry>,
    mesh: &Mesh,
    geometry_id: cad_ir::GeometryId,
) -> Vec<Option<u64>> {
    let placement = exact.map(DfmExactPlacement::from_consumed);
    triangle_cad_face_ids_with_placement(document, placement.as_ref(), mesh, geometry_id)
}

pub fn triangle_cad_face_ids_with_placement(
    document: Option<&cad_ir::Document>,
    exact: Option<&DfmExactPlacement>,
    mesh: &Mesh,
    geometry_id: cad_ir::GeometryId,
) -> Vec<Option<u64>> {
    let tri_count = mesh.indices.len() / 3;
    if let Some(exact) = exact.filter(|e| e.geometry_id == geometry_id) {
        if exact.viewport_uses_source_mesh {
            if let Some(doc) = document {
                if let Some(geometry) = doc.geometries.get(&geometry_id) {
                    if let cad_ir::GeometryData::Hybrid { triangle_face_map, .. } = &geometry.data {
                        if triangle_face_map.len() == tri_count {
                            return triangle_face_map.iter().map(|id| id.map(|i| i.0)).collect();
                        }
                    }
                }
            }
            return Vec::new();
        }
        if mesh.face_ids.len() == tri_count {
            return mesh
                .face_ids
                .iter()
                .map(|occt| exact.source_face_from_occt(*occt).map(|id| id.0))
                .collect();
        }
    }
    if let Some(doc) = document {
        if let Some(geometry) = doc.geometries.get(&geometry_id) {
            if let cad_ir::GeometryData::Hybrid { triangle_face_map, .. } = &geometry.data {
                if triangle_face_map.len() == tri_count {
                    return triangle_face_map.iter().map(|id| id.map(|i| i.0)).collect();
                }
            }
        }
    }
    Vec::new()
}

// ===========================================================================
// Shared document analysis engine (used by the UI and the headless CLI)
// ===========================================================================

pub fn geometry_of_ref(identity: &cad_ir_consumer::ConsumedModelRef) -> cad_ir::GeometryId {
    match identity {
        cad_ir_consumer::ConsumedModelRef::Node { geometry_id, .. }
        | cad_ir_consumer::ConsumedModelRef::Occurrence { geometry_id, .. } => *geometry_id,
    }
}

pub fn model_indices_for_refs(
    model_refs: &[cad_ir_consumer::ConsumedModelRef],
    geometry_id: cad_ir::GeometryId,
    model_count: usize,
) -> Vec<usize> {
    model_refs
        .iter()
        .enumerate()
        .filter_map(|(index, identity)| {
            (index < model_count && geometry_of_ref(identity) == geometry_id).then_some(index)
        })
        .collect()
}

/// Host data required to analyse every placed geometry of one cad-IR document.
pub struct DfmAnalysisRequest<'a> {
    pub document: &'a cad_ir::Document,
    pub exact_geometries: &'a [DfmExactPlacement],
    pub solids_by_geometry: &'a HashMap<cad_ir::GeometryId, Vec<Solid>>,
    pub model_refs: &'a [cad_ir_consumer::ConsumedModelRef],
    pub meshes: &'a [Mesh],
    pub features_by_geometry: &'a HashMap<cad_ir::GeometryId, Vec<ManufacturingFeature>>,
    pub context: &'a AnalysisContext,
    /// Previous results; entries with the same geometry id and context signature are reused.
    pub cache: &'a [DfmGeometryResult],
    /// Canonical exact geometry service (solids, verified identity maps, capabilities).
    pub exact_bundle: &'a crate::exact_geometry::ExactGeometryBundle,
}

pub struct DfmRunOutcome {
    pub results: Vec<DfmGeometryResult>,
    pub notes: Vec<String>,
    pub elapsed_ms: u128,
}

/// 后台并行 DFM 分析所需的拥有型输入（不克隆 OCCT 实体，保留身份表）。
pub struct DfmBackgroundInputs {
    document: std::sync::Arc<cad_ir::Document>,
    exact_geometries: Vec<DfmExactPlacement>,
    model_refs: Vec<cad_ir_consumer::ConsumedModelRef>,
    meshes: Vec<Mesh>,
    features_by_geometry: HashMap<cad_ir::GeometryId, Vec<ManufacturingFeature>>,
    context: AnalysisContext,
    cache: Vec<DfmGeometryResult>,
    exact_bundle: crate::exact_geometry::ExactGeometryBundle,
}

impl crate::MyCadApp {
    pub fn prepare_dfm_background_inputs(&self) -> Result<DfmBackgroundInputs, String> {
        let document = self.ir_document.clone().ok_or_else(|| "缺少 CAD-IR 文档".to_string())?;
        let context = self.dfm.build_context()?;
        let mut features_by_geometry: HashMap<cad_ir::GeometryId, Vec<ManufacturingFeature>> = HashMap::new();
        for item in &self.feature_results {
            if let Some(geometry_id) = item.geometry_id {
                features_by_geometry.entry(geometry_id).or_insert_with(|| self.dfm_features_for(geometry_id));
            }
        }
        Ok(DfmBackgroundInputs {
            document,
            exact_geometries: self.ir_exact_geometries.iter().map(DfmExactPlacement::from_consumed).collect(),
            model_refs: self.ir_model_refs.clone(),
            meshes: self.meshes.clone(),
            features_by_geometry,
            context,
            cache: self.dfm.results.clone(),
            exact_bundle: self.ir_exact_bundle.clone(),
        })
    }
}

pub fn execute_dfm_background(inputs: &DfmBackgroundInputs) -> DfmRunOutcome {
    let request = DfmAnalysisRequest {
        document: &inputs.document,
        exact_geometries: &inputs.exact_geometries,
        solids_by_geometry: &inputs.exact_bundle.solids_by_geometry,
        model_refs: &inputs.model_refs,
        meshes: &inputs.meshes,
        features_by_geometry: &inputs.features_by_geometry,
        context: &inputs.context,
        cache: &inputs.cache,
        exact_bundle: &inputs.exact_bundle,
    };
    run_document_analysis(&request)
}

/// Analyse every placed B-Rep / Hybrid geometry definition once. Instances that share a
/// `GeometryId` share one cached result and only differ in `model_indices`.
pub fn run_document_analysis(request: &DfmAnalysisRequest<'_>) -> DfmRunOutcome {
    let started = std::time::Instant::now();
    let signature = serde_json::to_string(request.context).unwrap_or_default();
    let document = request.document;
    let mut geometry_ids: Vec<cad_ir::GeometryId> = document
        .geometries
        .iter()
        .filter(|(_, geometry)| {
            matches!(
                geometry.data,
                cad_ir::GeometryData::BRep(_) | cad_ir::GeometryData::Hybrid { .. }
            )
        })
        .map(|(gid, _)| *gid)
        .collect();
    geometry_ids.sort_by_key(|gid| gid.0);
    let mut results: Vec<DfmGeometryResult> = Vec::new();
    let mut notes: Vec<String> = Vec::new();
    let empty_map: HashMap<IrTopologyId, u64> = HashMap::new();
    let empty_features: Vec<ManufacturingFeature> = Vec::new();
    for geometry_id in geometry_ids {
        let model_indices =
            model_indices_for_refs(request.model_refs, geometry_id, request.meshes.len());
        if model_indices.is_empty() {
            continue;
        }
        let brep = match &document.geometries[&geometry_id].data {
            cad_ir::GeometryData::BRep(brep) | cad_ir::GeometryData::Hybrid { brep, .. } => brep.clone(),
            _ => continue,
        };
        if let Some(cached) = request
            .cache
            .iter()
            .find(|r| r.geometry_id == geometry_id && r.signature == signature)
        {
            let mut cached = cached.clone();
            cached.model_indices = model_indices;
            results.push(cached);
            continue;
        }
        let exact = request.exact_geometries.iter().find(|e| e.geometry_id == geometry_id);
        let exact_entry = request.exact_bundle.entry(geometry_id);
        // Borrow the shared solids: cloning a `Solid` deep-copies the OCCT shape and
        // invalidates the TShape ids recorded in `occt_face_ids` / `occt_edge_ids`.
        let empty_solids: Vec<Solid> = Vec::new();
        let solids: &[Solid] = exact_entry
            .map(|e| e.solids.as_slice())
            .unwrap_or_else(|| request
                .solids_by_geometry
                .get(&geometry_id)
                .map(Vec::as_slice)
                .unwrap_or(empty_solids.as_slice()));
        let face_to_occt = exact_entry.map(|e| &e.occt_face_ids).unwrap_or(&empty_map);
        let edge_to_occt = exact_entry.map(|e| &e.occt_edge_ids).unwrap_or(&empty_map);
        if let Some(entry) = exact_entry {
            if entry.capabilities.display_mesh_only {
                notes.push(format!(
                    "几何 {}：仅显示网格，缺少精确 OCCT B-Rep；DFM 规则按 MissingInput 跳过，不生成无几何依据的风险",
                    geometry_id.0
                ));
                continue;
            }
            if entry.capabilities.exact_open_shell && !entry.capabilities.exact_solid {
                notes.push(format!(
                    "几何 {}：仅恢复精确开放壳，缺少闭合实体；实体包含/射线/干涉查询按 UnsupportedGeometry 跳过",
                    geometry_id.0
                ));
            }
            if entry.source == crate::exact_geometry::ExactGeometrySource::XdeFallback {
                notes.push(format!(
                    "几何 {}：精确实体来自 XDE 受控回退（源：{}），非 CAD-IR 正式恢复",
                    geometry_id.0, entry.geometry_quality
                ));
            }
            for note in &request.exact_bundle.notes {
                if note.starts_with(&format!("几何 {}：", geometry_id.0)) {
                    notes.push(note.clone());
                }
            }
        }
        let first_model = model_indices[0];
        let mesh = request.meshes.get(first_model).cloned();
        let tri_faces = match (exact, mesh.as_ref()) {
            (Some(exact), Some(mesh)) => {
                triangle_cad_face_ids_with_placement(Some(document), Some(exact), mesh, geometry_id)
            }
            _ => Vec::new(),
        };
        let features = request
            .features_by_geometry
            .get(&geometry_id)
            .unwrap_or(&empty_features)
            .clone();
        let mut adapter_notes: Vec<String> = Vec::new();
        if let Some(exact) = exact {
            if let Some(scale) = exact.unit_scale_to_mm {
                if (scale - 1.0).abs() > 1.0e-9 {
                    adapter_notes.push(format!(
                        "源单位换算 1 单位 = {scale} mm；DFM 分析按几何本地坐标（mm）计算，未对坐标做单位缩放"
                    ));
                }
            }
        }
        let geom_started = std::time::Instant::now();
        let adapter = DfmBrep::new(
            &brep,
            &solids,
            face_to_occt,
            edge_to_occt,
            mesh.as_ref(),
            &tri_faces,
        );
        if adapter.occt_face_count == 0 {
            adapter_notes.push(
                "该几何没有恢复的 OCCT 精确实体：面积/质心回退到显示网格三角化近似；包含判定、射线裁剪与面距离不可用，相关几何测量规则将报告缺失属性"
                    .to_string(),
            );
        }
        if tri_faces.is_empty() && mesh.is_some() {
            adapter_notes.push("视口网格缺少面映射：表面采样回退到面质心单点".to_string());
        }
        let provider = DfmFeatures { features: features.clone() };
        let input = dfm_rs::DfmInput::new(
            format!("geometry:{}", geometry_id.0),
            &adapter,
            &provider,
            request.context,
        );
        let faces: Vec<DfmFaceInfo> = adapter
            .face_ids()
            .into_iter()
            .filter_map(|id| {
                let props = adapter.face_properties(*id)?;
                Some(DfmFaceInfo {
                    id: id.0,
                    area: props.area,
                    centroid: [props.centroid.x, props.centroid.y, props.centroid.z],
                    normal: [props.normal.x, props.normal.y, props.normal.z],
                    surface_kind: props.surface_kind,
                })
            })
            .collect();
        if std::env::var("DFM_DEBUG").is_ok() {
            eprintln!("DFM_DEBUG geom {} faces={} occt={} prep={:?}", geometry_id.0, brep.faces.len(), adapter.occt_face_count, geom_started.elapsed());
        }
        match dfm_rs::analyze_process(&input) {
            Ok(analysis) => {
                let rows = build_rows(&analysis);
                results.push(DfmGeometryResult {
                    geometry_id,
                    model_indices,
                    signature: signature.clone(),
                    face_count: adapter.face_ids().len(),
                    occt_face_count: adapter.occt_face_count,
                    faces,
                    features,
                    analysis,
                    rows,
                    notes: adapter_notes,
                });
            }
            Err(error) => {
                notes.push(format!("Geometry {} 分析失败：{error}", geometry_id.0));
            }
        }
    }
    DfmRunOutcome { results, notes, elapsed_ms: started.elapsed().as_millis() }
}

/// Rule-pack identity exported instead of every rule body.
pub struct ReportRuleInfo {
    pub rule_set_name: Option<String>,
    pub rule_set_imported: bool,
    pub disabled_rules: Vec<String>,
}

/// Build the `drafton.dfm-report.v1` JSON document shared by the UI export and CLI.
pub fn build_report_json(
    document_path: Option<&str>,
    elapsed_ms: u128,
    context: &AnalysisContext,
    rule_info: &ReportRuleInfo,
    results: &[DfmGeometryResult],
    model_names: &[String],
    model_hierarchies: &[Vec<String>],
    notes: &[String],
    exact_geometry: Option<&crate::exact_geometry::ExactGeometryBundle>,
) -> serde_json::Value {
    let mut context_json = serde_json::to_value(context).unwrap_or(serde_json::Value::Null);
    if let Some(object) = context_json.as_object_mut() {
        object.insert(
            "rule_set".into(),
            serde_json::json!({
                "name": rule_info.rule_set_name,
                "imported": rule_info.rule_set_imported,
                "disabled_rules": rule_info.disabled_rules,
            }),
        );
    }
    let results_json: Vec<serde_json::Value> = results
        .iter()
        .map(|result| {
            let instances: Vec<serde_json::Value> = result
                .model_indices
                .iter()
                .map(|index| {
                    serde_json::json!({
                        "model_index": index,
                        "name": model_names.get(*index),
                        "hierarchy": model_hierarchies.get(*index),
                    })
                })
                .collect();
            serde_json::json!({
                "geometry_id": result.geometry_id.0,
                "instances": instances,
                "face_count": result.face_count,
                "occt_face_count": result.occt_face_count,
                "faces": result.faces.iter().map(|f| serde_json::json!({
                    "id": f.id,
                    "area": f.area,
                    "centroid": f.centroid,
                    "normal": f.normal,
                    "surface_kind": f.surface_kind,
                })).collect::<Vec<_>>(),
                "features": result.features.iter().map(|f| serde_json::json!({
                    "feature_id": f.feature_id.0,
                    "kind": f.kind,
                    "face_ids": f.face_ids.iter().map(|t| t.0).collect::<Vec<_>>(),
                    "edge_ids": f.edge_ids.iter().map(|t| t.0).collect::<Vec<_>>(),
                    "parameters": f.parameters,
                })).collect::<Vec<_>>(),
                "findings": result.rows.iter().map(|row| serde_json::json!({
                    "severity": row.severity.as_str(),
                    "rule_based": row.rule_based,
                    "title": row.title,
                    "attribute": row.attribute,
                    "measured": row.measured,
                    "threshold": row.threshold,
                    "unit": row.unit,
                    "message": row.message,
                    "suggestion": row.suggestion,
                    "source": row.source,
                    "face_ids": row.face_ids,
                    "edge_ids": row.edge_ids,
                    "feature_ids": row.feature_ids,
                    "risk_hint": row.risk_hint,
                })).collect::<Vec<_>>(),
                "analysis": result.analysis,
                "notes": result.notes,
            })
        })
        .collect();
    serde_json::json!({
        "schema": "drafton.dfm-report.v1",
        "dfm_rs_version": "1.0.0",
        "document": document_path,
        "elapsed_ms": elapsed_ms,
        "context": context_json,
        "exact_geometry": exact_geometry.map(|bundle| bundle.report()),
        "results": results_json,
        "notes": notes,
    })
}

fn parse_process_arg(text: &str) -> Result<ManufacturingProcess, String> {
    match text.to_ascii_lowercase().replace('-', "_").as_str() {
        "cnc" | "cnc_machining" | "machining" => Ok(ManufacturingProcess::CncMachining),
        "injection" | "injection_molding" | "molding" => Ok(ManufacturingProcess::InjectionMolding),
        "sheet" | "sheet_metal" | "bending" => Ok(ManufacturingProcess::SheetMetal),
        "additive" | "additive_manufacturing" | "3d_printing" => {
            Ok(ManufacturingProcess::AdditiveManufacturing)
        }
        "casting" | "investment_casting" => Ok(ManufacturingProcess::InvestmentCasting),
        other => Err(format!("unknown process '{other}'")),
    }
}

fn parse_rule_mode_arg(text: &str) -> Result<RuleMode, String> {
    match text.to_ascii_lowercase().replace('-', "_").as_str() {
        "palmetto" | "palmetto_compatible" | "compatible" => Ok(RuleMode::PalmettoCompatible),
        "industrial" | "industrial_corrected" | "corrected" => Ok(RuleMode::IndustrialCorrected),
        other => Err(format!("unknown rule mode '{other}'")),
    }
}

/// Headless acceptance entry point:
/// `drafton --dfm-report model.step output.json [process] [rule_mode]`.
/// Uses the exact same STEP/XDE -> cad-IR -> consumer -> DFM pipeline as the UI.
pub fn run_cli(args: &[std::ffi::OsString]) -> Result<(), String> {
    if args.len() < 4 || args.len() > 6 {
        return Err("usage: drafton --dfm-report model.step output.json [process] [rule_mode]".into());
    }
    let model_path = PathBuf::from(&args[2]);
    let output_path = PathBuf::from(&args[3]);
    let process = match args.get(4) {
        Some(value) => parse_process_arg(&value.to_string_lossy())?,
        None => ManufacturingProcess::CncMachining,
    };
    let rule_mode = match args.get(5) {
        Some(value) => parse_rule_mode_arg(&value.to_string_lossy())?,
        None => RuleMode::IndustrialCorrected,
    };
    let started = std::time::Instant::now();
    let debug = std::env::var("DFM_DEBUG").is_ok();
    let is_step = model_path
        .extension()
        .and_then(|value| value.to_str())
        .is_some_and(|value| matches!(value.to_ascii_lowercase().as_str(), "step" | "stp"));
    let document = if is_step {
        crate::step_ir_import::import_step_with_progress(&model_path, |_, _, _| {})
    } else {
        cad_ir::formats::import_document(&model_path).map_err(|error| format!("导入失败：{error}"))
    }
    .map_err(|error| format!("导入失败：{error}"))?;
    let scene = cad_ir_consumer::consume(&document)
        .map_err(|errors| format!("cad-IR Document 验证失败：{errors:#?}"))?;
    let cad_ir_consumer::ConsumedScene { models, exact_geometries, diagnostics, .. } = scene;
    if std::env::var("DFM_DEBUG").is_ok() {
        for diag in &diagnostics {
            eprintln!("DFM_DEBUG diag {diag}");
        }
    }
    let model_refs: Vec<cad_ir_consumer::ConsumedModelRef> =
        models.iter().map(|model| model.identity).collect();
    let meshes: Vec<Mesh> = models.iter().map(|model| model.mesh.clone()).collect();
    let model_names: Vec<String> = models.iter().map(|model| model.name.clone()).collect();
    let model_hierarchies: Vec<Vec<String>> =
        models.iter().map(|model| model.hierarchy.clone()).collect();
    if debug { eprintln!("DFM_DEBUG stage import+consume {:?}", started.elapsed()); }
    let exact_bundle = crate::exact_geometry::ExactGeometryBundle::build(&document, &exact_geometries);
    if debug { eprintln!("DFM_DEBUG stage exact_bundle {:?}", started.elapsed()); }
    let solids_by_geometry = exact_bundle.solids_by_geometry.clone();
    let mut state = DfmState::default();
    state.process = process;
    state.rule_mode = rule_mode;
    let context = state.build_context()?;
    // Feature input: run the same Quiddity bridge the GUI uses, per B-Rep geometry.
    let mut cli_notes: Vec<String> = Vec::new();
    let mut features_by_geometry: HashMap<cad_ir::GeometryId, Vec<ManufacturingFeature>> = HashMap::new();
    let unit_scale = document
        .units
        .convert_length(1.0, cad_ir::UnitSystem::Millimeter)
        .unwrap_or(1.0);
    for (geometry_id, geometry) in &document.geometries {
        let brep = match &geometry.data {
            cad_ir::GeometryData::BRep(brep) | cad_ir::GeometryData::Hybrid { brep, .. } => brep,
            _ => continue,
        };
        let recognized = (|| -> Result<(Vec<ManufacturingFeature>, Vec<String>), String> {
            let (graph, _isolation) = crate::topology::brep_aag::BrepAag::build_isolated_components(brep)
                .map_err(|error| format!("AAG 构建失败：{error}"))?;
            let frames = cad_ir::topology::BRepParameterFrames::from_document(&document, *geometry_id)
                .map_err(|error| format!("参数帧构建失败：{error}"))?;
            let recognition =
                crate::machining::legacy_quiddity::recognize_brep_with_frames(brep, &graph, unit_scale, None, &frames)
                    .map_err(|error| format!("Quiddity 识别失败：{error}"))?;
            let features = manufacturing_features_from_recognized(recognition.features.iter());
            Ok((features, recognition.diagnostics))
        })();
        match recognized {
            Ok((features, diagnostics)) => {
                if !diagnostics.is_empty() {
                    cli_notes.push(format!(
                        "Geometry {} Quiddity 特征识别诊断：{}",
                        geometry_id.0,
                        diagnostics.join("；")
                    ));
                }
                features_by_geometry.insert(*geometry_id, features);
            }
            Err(error) => {
                cli_notes.push(format!("Geometry {} 特征识别不可用（{error}）；该几何按无宿主特征分析", geometry_id.0));
            }
        }
    }
    let placements: Vec<DfmExactPlacement> =
        exact_geometries.iter().map(DfmExactPlacement::from_consumed).collect();
    let request = DfmAnalysisRequest {
        document: &document,
        exact_geometries: &placements,
        solids_by_geometry: &solids_by_geometry,
        model_refs: &model_refs,
        meshes: &meshes,
        features_by_geometry: &features_by_geometry,
        context: &context,
        cache: &[],
        exact_bundle: &exact_bundle,
    };
    if debug { eprintln!("DFM_DEBUG stage features {:?}", started.elapsed()); }
    let outcome = run_document_analysis(&request);
    if debug { eprintln!("DFM_DEBUG stage analysis {:?}", started.elapsed()); }
    let report = build_report_json(
        Some(&model_path.display().to_string()),
        outcome.elapsed_ms,
        &context,
        &ReportRuleInfo { rule_set_name: None, rule_set_imported: false, disabled_rules: Vec::new() },
        &outcome.results,
        &model_names,
        &model_hierarchies,
        &[cli_notes.clone(), outcome.notes.clone()].concat(),
        Some(&exact_bundle),
    );
    let text = serde_json::to_string_pretty(&report).map_err(|e| format!("序列化失败：{e}"))?;
    std::fs::write(&output_path, text)
        .map_err(|e| format!("写入 {} 失败：{e}", output_path.display()))?;
    let mut errors = 0usize;
    let mut warnings = 0usize;
    let mut infos = 0usize;
    for result in &outcome.results {
        errors += result.error_count();
        warnings += result.warning_count();
        infos += result.info_count();
    }
    println!(
        "DFM_CLI model={} process={} rule_mode={} geometries={} instances={} faces={} errors={} warnings={} infos={} notes={} elapsed_ms={} total_ms={} output={}",
        model_path.display(),
        process.as_str(),
        rule_mode.as_str(),
        outcome.results.len(),
        outcome.results.iter().map(|r| r.model_indices.len()).sum::<usize>(),
        outcome.results.iter().map(|r| r.face_count).sum::<usize>(),
        errors,
        warnings,
        infos,
        outcome.notes.len(),
        outcome.elapsed_ms,
        started.elapsed().as_millis(),
        output_path.display()
    );
    for note in &outcome.notes {
        println!("DFM_CLI_NOTE {note}");
    }
    Ok(())
}

/// Convert recognised Quiddity features (any geometry) into DFM-rs manufacturing features.
/// Shared by the GUI (features from the recognition results) and the headless CLI.
pub fn manufacturing_features_from_recognized<'a>(
    recognized: impl IntoIterator<Item = &'a crate::machining::legacy_quiddity::RecognizedFeature>,
) -> Vec<ManufacturingFeature> {
    let mut seen: HashSet<String> = HashSet::new();
    let mut features = Vec::new();
    for feature in recognized {
        let feature_id = match feature.native_recognition_id.as_ref() {
            Some(id) if !id.is_empty() => format!("quiddity:native:{id}"),
            _ => format!(
                "quiddity:{}:{}:{}",
                feature.family, feature.evidence_index, feature.family_record_index
            ),
        };
        if !seen.insert(feature_id.clone()) {
            continue;
        }
        let mut face_ids: Vec<TopologyId> = feature
            .defining_faces
            .iter()
            .chain(feature.constituent_faces.iter())
            .chain(feature.instance_face_groups.iter().flatten())
            .map(|id| TopologyId(id.0))
            .collect();
        face_ids.sort_by_key(|t| t.0);
        face_ids.dedup();
        let mut edge_ids: Vec<TopologyId> = feature
            .defining_edges
            .iter()
            .chain(feature.boundary_edges.iter())
            .map(|id| TopologyId(id.0))
            .collect();
        edge_ids.sort_by_key(|t| t.0);
        edge_ids.dedup();
        features.push(ManufacturingFeature {
            feature_id: FeatureId(feature_id),
            kind: feature_kind_of_family(&feature.family),
            face_ids,
            edge_ids,
            parameters: attribute_map_from_json(&feature.parameters),
        });
    }
    features.sort_by(|a, b| a.feature_id.0.cmp(&b.feature_id.0));
    features
}

// ===========================================================================
// MyCadApp integration
// ===========================================================================

impl crate::MyCadApp {
    /// Clear DFM document-scoped state when a new document is loaded.
    pub fn dfm_reset_document_state(&mut self) {
        self.dfm.results.clear();
        self.dfm.selected = None;
        self.dfm.overlay = DfmOverlay::None;
        self.dfm.triangle_colors.clear();
        self.dfm.notes.clear();
        self.dfm.last_signature.clear();
        self.dfm.last_elapsed_ms = 0;
        self.dfm.status = "尚未执行 DFM 分析".to_string();
        self.dfm.report_status.clear();
    }

    fn dfm_exact_for(&self, geometry_id: cad_ir::GeometryId, model_index: usize) -> Option<&cad_ir_consumer::ConsumedExactGeometry> {
        self.ir_exact_geometries.iter().find(|exact| {
            exact.geometry_id == geometry_id && exact.viewport_model_index == Some(model_index)
        })
    }

    /// Convert the Quiddity recognised features of one geometry into DFM features.
    fn dfm_features_for(&self, geometry_id: cad_ir::GeometryId) -> Vec<ManufacturingFeature> {
        let recognized: Vec<&crate::machining::legacy_quiddity::RecognizedFeature> = self
            .feature_results
            .iter()
            .filter(|item| item.geometry_id == Some(geometry_id))
            .map(|item| &item.feature)
            .collect();
        manufacturing_features_from_recognized(recognized)
    }

    /// Run (or re-run) DFM analysis for every placed cad-IR geometry definition.
    pub fn dfm_run_analysis(&mut self) {
        let Some(document) = self.ir_document.clone() else {
            self.dfm.status = "DFM 分析需要 CAD-IR 精确 B-Rep：请通过“导入”路线载入模型（当前文档没有 IR 拓扑）".into();
            self.log(self.dfm.status.clone());
            return;
        };
        let context = match self.dfm.build_context() {
            Ok(context) => context,
            Err(error) => {
                self.dfm.status = format!("DFM 配置无效：{error}");
                self.log(self.dfm.status.clone());
                return;
            }
        };
        // Convert Quiddity features once per geometry definition (shared by instances).
        let mut features_by_geometry: HashMap<cad_ir::GeometryId, Vec<ManufacturingFeature>> = HashMap::new();
        for item in &self.feature_results {
            if let Some(geometry_id) = item.geometry_id {
                features_by_geometry.entry(geometry_id).or_insert_with(|| self.dfm_features_for(geometry_id));
            }
        }
        let cache = self.dfm.results.clone();
        let placements: Vec<DfmExactPlacement> =
            self.ir_exact_geometries.iter().map(DfmExactPlacement::from_consumed).collect();
        let request = DfmAnalysisRequest {
            document: &document,
            exact_geometries: &placements,
            solids_by_geometry: &self.ir_solids_by_geometry,
            model_refs: &self.ir_model_refs,
            meshes: &self.meshes,
            features_by_geometry: &features_by_geometry,
            context: &context,
            cache: &cache,
            exact_bundle: &self.ir_exact_bundle,
        };
        let outcome = run_document_analysis(&request);
        self.dfm.last_elapsed_ms = outcome.elapsed_ms;
        self.dfm.results = outcome.results;
        self.dfm.selected = None;
        self.dfm.notes = outcome.notes;
        let row_count = self.dfm.total_rows();
        let errors: usize = self.dfm.results.iter().map(|r| r.error_count()).sum();
        let warnings: usize = self.dfm.results.iter().map(|r| r.warning_count()).sum();
        let infos: usize = self.dfm.results.iter().map(|r| r.info_count()).sum();
        let candidate = dfm_manufacturing_candidate_summary(&self.dfm.results)
            .map(|summary| format!("；{summary}"))
            .unwrap_or_default();
        self.dfm.status = format!(
            "DFM 分析完成：{} 个几何 / {} 个面 / {} 项问题（错误 {}，警告 {}，提示 {}）/ {} ms{candidate}",
            self.dfm.results.len(),
            self.dfm.results.iter().map(|r| r.face_count).sum::<usize>(),
            row_count,
            errors,
            warnings,
            infos,
            self.dfm.last_elapsed_ms
        );
        self.log(self.dfm.status.clone());
        // Deterministic process candidate is applied automatically here; no manual button.
        self.ai_apply_process_candidate();
        // Drop stale highlights and rebuild the active overlay.
        self.dfm_clear_selection_highlight();
        self.dfm_rebuild_overlay();
    }

    /// Clear only the highlight sets produced by DFM selection.
    pub fn dfm_clear_selection_highlight(&mut self) {
        let mut changed: Vec<usize> = Vec::new();
        changed.extend(self.feature_highlight_triangles.keys().copied());
        changed.extend(self.feature_highlight_edge_ids.keys().map(|(index, _)| *index));
        changed.extend(self.feature_highlight_models.drain());
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.selected_aag_feature = None;
        self.active_feature_category = None;
        self.dfm.selected = None;
        for index in changed {
            self.mark_model_dirty(index);
        }
        self.geometry_dirty = true;
        self.render_dirty = true;
    }

    /// Highlight every original face referenced by a finding on all placed instances.
    pub fn dfm_select_finding(&mut self, result_index: usize, row_index: usize) {
        let Some(result) = self.dfm.results.get(result_index).cloned() else { return };
        let Some(row) = result.rows.get(row_index).cloned() else { return };
        self.dfm_clear_selection_highlight();
        let mut face_ids: HashSet<u64> = row.face_ids.iter().copied().collect();
        for feature_id in &row.feature_ids {
            if let Some(feature) = result.features.iter().find(|f| f.feature_id.0 == *feature_id) {
                face_ids.extend(feature.face_ids.iter().map(|id| id.0));
            }
        }
        let edge_ids: HashSet<u64> = row.edge_ids.iter().copied().collect();
        let mut any = false;
        for &model_index in &result.model_indices {
            let triangles = self.resolve_highlight_triangles(
                model_index,
                Some(result.geometry_id),
                face_ids.iter().map(|id| ir_id(*id)),
            );
            let edges = self.resolve_highlight_edge_ids(
                model_index,
                Some(result.geometry_id),
                edge_ids.iter().map(|id| ir_id(*id)),
            );
            if !triangles.is_empty() {
                self.feature_highlight_triangles.entry(model_index).or_default().extend(triangles);
                any = true;
            }
            if !edges.is_empty() {
                self.feature_highlight_edge_ids
                    .entry((model_index, result.geometry_id))
                    .or_default()
                    .extend(edges);
                any = true;
            }
        }
        if !any {
            self.feature_highlight_models.extend(result.model_indices.iter().copied());
        }
        self.selected_model = result.model_indices.first().copied();
        self.selected_face = None;
        self.selected_edge = None;
        self.dfm.selected = Some((result_index, row_index));
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "DFM：{}（{} 个面，{} 个实例）",
            row.title,
            face_ids.len(),
            result.model_indices.len()
        );
    }

    pub fn dfm_clear_highlights(&mut self) {
        self.dfm_clear_selection_highlight();
        self.dfm.overlay = DfmOverlay::None;
        self.dfm.triangle_colors.clear();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = "已清除 DFM 高亮与着色".into();
    }

    /// Compute the per-face overlay colours for the active overlay mode.
    fn dfm_overlay_face_colors(&self, result: &DfmGeometryResult) -> HashMap<u64, [f32; 3]> {
        let mut colors: HashMap<u64, [f32; 3]> = HashMap::new();
        let metrics = &result.analysis.metrics;
        let face_value = |face: u64, attribute: &str| -> Option<f64> {
            metrics.get(&format!("face:{face}:{attribute}")).copied()
        };
        match self.dfm.overlay {
            DfmOverlay::None => {}
            DfmOverlay::Severity => {
                let mut apply = |severity: Severity, faces: &[u64]| {
                    let color = severity_srgb(severity);
                    for face in faces {
                        colors
                            .entry(*face)
                            .and_modify(|existing| {
                                let existing_rank = severity_rank_from_srgb(*existing);
                                if severity_rank(severity) < existing_rank {
                                    *existing = color;
                                }
                            })
                            .or_insert(color);
                    }
                };
                for violation in &result.analysis.report.violations {
                    let (faces, _, feature_ids) = split_refs(&violation.entity_refs);
                    let mut faces = faces;
                    for feature_id in &feature_ids {
                        if let Some(feature) = result.features.iter().find(|f| f.feature_id.0 == *feature_id) {
                            faces.extend(feature.face_ids.iter().map(|id| id.0));
                        }
                    }
                    apply(violation.severity, &faces);
                }
                for finding in &result.analysis.findings {
                    let (faces, _, feature_ids) = split_refs(&finding.entity_refs);
                    let mut faces = faces;
                    for feature_id in &feature_ids {
                        if let Some(feature) = result.features.iter().find(|f| f.feature_id.0 == *feature_id) {
                            faces.extend(feature.face_ids.iter().map(|id| id.0));
                        }
                    }
                    apply(finding.severity, &faces);
                }
            }
            DfmOverlay::Thickness => {
                for face in self.dfm_overlay_faces(result) {
                    if let Some(value) = face_value(face, "local_thickness") {
                        colors.insert(face, thickness_color(value));
                    }
                }
            }
            DfmOverlay::Draft => {
                for face in self.dfm_overlay_faces(result) {
                    if let Some(value) = face_value(face, "draft_angle") {
                        colors.insert(face, draft_color(value));
                    }
                }
            }
            DfmOverlay::Undercut => {
                for face in self.dfm_overlay_faces(result) {
                    if let Some(value) = face_value(face, "has_undercut").or_else(|| face_value(face, "is_undercut")) {
                        colors.insert(face, ok_color(value < 0.5));
                    }
                }
            }
            DfmOverlay::ToolAccess => {
                for face in self.dfm_overlay_faces(result) {
                    if let Some(value) = face_value(face, "is_accessible_cnc") {
                        colors.insert(face, ok_color(value > 0.5));
                    }
                }
            }
        }
        colors
    }

    /// Face ids present in the analysis metrics (`face:{id}:*` keys).
    fn dfm_overlay_faces(&self, result: &DfmGeometryResult) -> Vec<u64> {
        let mut faces: Vec<u64> = Vec::new();
        for key in result.analysis.metrics.keys() {
            if let Some(rest) = key.strip_prefix("face:") {
                if let Some((id, _)) = rest.split_once(':') {
                    if let Ok(face) = id.parse::<u64>() {
                        faces.push(face);
                    }
                }
            }
        }
        faces.sort_unstable();
        faces.dedup();
        faces
    }

    /// Rebuild the per-triangle overlay colour maps from the selected result.
    pub fn dfm_rebuild_overlay(&mut self) {
        self.dfm.triangle_colors.clear();
        if self.dfm.overlay != DfmOverlay::None {
            if let Some(result) = self.dfm.selected_result().cloned() {
                let face_colors = self.dfm_overlay_face_colors(&result);
                if !face_colors.is_empty() {
                    for &model_index in &result.model_indices {
                        let Some(mesh) = self.meshes.get(model_index) else { continue };
                        let exact = self.dfm_exact_for(result.geometry_id, model_index);
                        let tri_faces = triangle_cad_face_ids(
                            self.ir_document.as_deref(),
                            exact,
                            mesh,
                            result.geometry_id,
                        );
                        if tri_faces.is_empty() {
                            continue;
                        }
                        let mut map = HashMap::new();
                        for (triangle, face) in tri_faces.iter().enumerate() {
                            if let Some(face) = face {
                                if let Some(color) = face_colors.get(face) {
                                    map.insert(triangle, *color);
                                }
                            }
                        }
                        if !map.is_empty() {
                            self.dfm.triangle_colors.insert(model_index, map);
                        }
                    }
                }
            }
        }
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        if self.dfm.overlay != DfmOverlay::None {
            let count: usize = self.dfm.triangle_colors.values().map(|m| m.len()).sum();
            self.status = format!("DFM {}：{} 个三角形已着色", self.dfm.overlay.label(), count);
        }
    }

    pub fn dfm_set_overlay(&mut self, overlay: DfmOverlay) {
        self.dfm.overlay = overlay;
        self.dfm_rebuild_overlay();
    }

    // ----- 7.4 rule management ------------------------------------------------

    /// Materialise the active rule pack for editing and replace it with the edited pack.
    fn dfm_replace_rule_set(&mut self, new_set: RuleSet, message: String) {
        self.dfm.rule_set = Some(new_set);
        self.dfm.rule_status = message;
    }

    pub fn dfm_toggle_rule(&mut self, rule_id: &str, enabled: bool) {
        if enabled {
            self.dfm.disabled_rules.remove(rule_id);
            self.dfm.rule_status = format!("已启用规则 {rule_id}");
        } else {
            self.dfm.disabled_rules.insert(rule_id.to_string());
            self.dfm.rule_status = format!("已停用规则 {rule_id}");
        }
    }

    pub fn dfm_set_rule_threshold(&mut self, rule_id: &str, value: f64, unit: &str) {
        let base = match self.dfm.active_rule_set() {
            Ok(set) => set,
            Err(error) => {
                self.dfm.rule_status = format!("无法编辑规则包：{error}");
                return;
            }
        };
        let mut builder = RulePackBuilder::from_rule_set(base);
        if let Err(error) = builder.set_threshold_in(rule_id, value, unit) {
            self.dfm.rule_status = format!("阈值修改失败：{error}");
            return;
        }
        match builder.build() {
            Ok(new_set) => self.dfm_replace_rule_set(
                new_set,
                format!("已修改 {rule_id} 阈值 = {value} {unit}（数据修改，无需重新编译；点击“开始分析”生效）"),
            ),
            Err(error) => self.dfm.rule_status = format!("阈值修改失败：{error}"),
        }
    }

    pub fn dfm_set_rule_severity(&mut self, rule_id: &str, severity: Severity) {
        let base = match self.dfm.active_rule_set() {
            Ok(set) => set,
            Err(error) => {
                self.dfm.rule_status = format!("无法编辑规则包：{error}");
                return;
            }
        };
        let mut builder = RulePackBuilder::from_rule_set(base);
        if let Err(error) = builder.set_severity(rule_id, severity) {
            self.dfm.rule_status = format!("严重等级修改失败：{error}");
            return;
        }
        match builder.build() {
            Ok(new_set) => self.dfm_replace_rule_set(
                new_set,
                format!("已修改 {rule_id} 严重等级为 {}（点击“开始分析”生效）", severity_label(severity)),
            ),
            Err(error) => self.dfm.rule_status = format!("严重等级修改失败：{error}"),
        }
    }

    pub fn dfm_import_rule_pack(&mut self, path: &Path) {
        match rules::load_custom_rule_pack_path(path) {
            Ok(set) => {
                let conflicts = rules::detect_rule_conflicts(&set);
                self.dfm.rule_status = format!(
                    "已导入规则包 {}（{} 条规则，{} 项冲突）",
                    set.name,
                    set.rules.len(),
                    conflicts.len()
                );
                self.dfm.rule_set = Some(set);
                self.dfm.rule_set_imported = true;
                self.dfm.disabled_rules.clear();
                if self.dfm.rule_mode != RuleMode::Custom {
                    // Imported packs are custom rules; keep a compatible mode.
                    self.dfm.rule_mode = RuleMode::Custom;
                }
            }
            Err(error) => {
                self.dfm.rule_status = format!("规则包导入失败：{error}");
            }
        }
        self.log(self.dfm.rule_status.clone());
    }

    pub fn dfm_restore_builtin_rules(&mut self) {
        self.dfm.rule_set = None;
        self.dfm.rule_set_imported = false;
        self.dfm.disabled_rules.clear();
        if self.dfm.rule_mode == RuleMode::Custom {
            self.dfm.rule_mode = RuleMode::IndustrialCorrected;
        }
        self.dfm.rule_status = "已恢复内置规则包".into();
    }

    pub fn dfm_save_rule_pack(&mut self, path: &Path) {
        match self.dfm.active_rule_set() {
            Ok(set) => match rules::save_rule_set_to_path(&set, path) {
                Ok(()) => self.dfm.rule_status = format!("规则包已保存：{}", path.display()),
                Err(error) => self.dfm.rule_status = format!("规则包保存失败：{error}"),
            },
            Err(error) => self.dfm.rule_status = format!("规则包保存失败：{error}"),
        }
        self.log(self.dfm.rule_status.clone());
    }

    /// Export the current DFM analysis (context + per-geometry `ProcessAnalysis`) as JSON.
    pub fn dfm_export_report(&mut self, path: &Path) {
        if self.dfm.results.is_empty() {
            self.dfm.report_status = "没有可导出的 DFM 分析结果，请先执行分析".into();
            return;
        }
        let context = match self.dfm.build_context() {
            Ok(context) => context,
            Err(error) => {
                self.dfm.report_status = format!("导出失败：{error}");
                return;
            }
        };
        let model_names: Vec<String> = self.models.iter().map(|m| m.name.clone()).collect();
        let model_hierarchies: Vec<Vec<String>> = self.models.iter().map(|m| m.hierarchy.clone()).collect();
        let rule_info = ReportRuleInfo {
            rule_set_name: self.dfm.rule_set.as_ref().map(|s| s.name.clone()),
            rule_set_imported: self.dfm.rule_set_imported,
            disabled_rules: {
                let mut ids: Vec<String> = self.dfm.disabled_rules.iter().cloned().collect();
                ids.sort();
                ids
            },
        };
        let document_path = self.current_file.as_ref().map(|p| p.display().to_string());
        let report = build_report_json(
            document_path.as_deref(),
            self.dfm.last_elapsed_ms,
            &context,
            &rule_info,
            &self.dfm.results,
            &model_names,
            &model_hierarchies,
            &self.dfm.notes,
            Some(&self.ir_exact_bundle),
        );
        match serde_json::to_string_pretty(&report) {
            Ok(text) => match std::fs::write(path, text) {
                Ok(()) => {
                    self.dfm.report_status = format!("DFM 报告已导出：{}", path.display());
                    self.log(self.dfm.report_status.clone());
                }
                Err(error) => self.dfm.report_status = format!("报告写入失败：{error}"),
            },
            Err(error) => self.dfm.report_status = format!("报告序列化失败：{error}"),
        }
    }

    // ----- 7.2 Ribbon tab -----------------------------------------------------

    pub fn dfm_ribbon(&mut self, ui: &mut egui::Ui) {
        crate::ribbon_group(ui, "分析", |ui| {
            ui.horizontal(|ui| {
                if crate::ribbon_button(
                    ui,
                    "▶\n开始分析",
                    "对当前文档的全部 cad-IR 精确几何执行 DFM 分析（按 GeometryId 缓存，重复零件共享结果）",
                ) {
                    self.dfm_run_analysis();
                    self.dfm.show_window = true;
                }
                if crate::ribbon_button(ui, "▤\n分析报告", "打开/关闭 DFM 分析结果、规则管理与报告窗口") {
                    self.dfm.show_window = !self.dfm.show_window;
                }
                if crate::ribbon_button(ui, "✕\n清除高亮", "清除 DFM 问题高亮、云图着色与问题选择") {
                    self.dfm_clear_highlights();
                }
            });
        });
        ui.separator();
        crate::ribbon_group(ui, "制造工艺", |ui| {
            ui.horizontal(|ui| {
                for process in DfmState::PROCESSES {
                    let active = self.dfm.process == process;
                    let label = format!(
                        "{}\n{}",
                        if active { "✓" } else { " " },
                        DfmState::process_ribbon_label(process)
                    );
                    let tip = format!(
                        "选择制造工艺：{}（切换后需重新分析）",
                        DfmState::process_label(process)
                    );
                    if crate::ribbon_button(ui, &label, &tip) && !active {
                        self.dfm.process = process;
                        self.ai.model_ready = None;
                        self.dfm.status = format!(
                            "已切换工艺为 {}（点击“开始分析”重新计算）",
                            DfmState::process_label(process)
                        );
                    }
                }
            });
        });
        ui.separator();
        crate::ribbon_group(ui, "规则管理", |ui| {
            ui.horizontal(|ui| {
                if crate::ribbon_button(ui, "⇩\n导入", "导入 JSON / CSV 规则包（严格 JSON Schema 校验、单位换算与冲突检测）") {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("规则包 (JSON/CSV)", &["json", "csv"])
                        .pick_file()
                    {
                        self.dfm_import_rule_pack(&path);
                        self.dfm.show_window = true;
                    }
                }
                if crate::ribbon_button(ui, "▣\n保存", "将当前规则包（含阈值修改与停用结果）导出为 JSON") {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("规则包 (JSON)", &["json"])
                        .set_file_name("dfm-rules.json")
                        .save_file()
                    {
                        self.dfm_save_rule_pack(&path);
                    }
                }
                if crate::ribbon_button(ui, "↺\n恢复内置", "放弃导入与修改，恢复当前规则模式的内置 45 条规则包") {
                    self.dfm_restore_builtin_rules();
                }
                if crate::ribbon_button(ui, "⚙\n规则管理", "在 DFM 窗口中编辑规则启用/停用、阈值与严重等级") {
                    self.dfm.show_window = true;
                }
            });
        });
        ui.separator();
        crate::ribbon_group(ui, "三维着色", |ui| {
            ui.horizontal(|ui| {
                for overlay in [
                    DfmOverlay::Severity,
                    DfmOverlay::Thickness,
                    DfmOverlay::Draft,
                    DfmOverlay::Undercut,
                    DfmOverlay::ToolAccess,
                    DfmOverlay::None,
                ] {
                    let active = self.dfm.overlay == overlay;
                    let label = format!(
                        "{}\n{}",
                        if active { "✓" } else { " " },
                        overlay.label()
                    );
                    if crate::ribbon_button(ui, &label, "按当前分析结果着色（问题严重等级 / 壁厚 / 拔模角 / 倒扣 / 刀具可达性）") {
                        self.dfm_set_overlay(overlay);
                    }
                }
            });
        });
        ui.separator();
        crate::ribbon_group(ui, "报告", |ui| {
            ui.horizontal(|ui| {
                if crate::ribbon_button(ui, "⇧\n导出报告", "导出 JSON 报告：分析上下文、每个几何的 ProcessAnalysis、问题列表与实例映射") {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("DFM 报告 (JSON)", &["json"])
                        .set_file_name("dfm-report.json")
                        .save_file()
                    {
                        self.dfm_export_report(&path);
                        self.dfm.show_window = true;
                    }
                }
            });
        });
    }

    // ----- 7.3 / 7.4 Window ---------------------------------------------------

    pub fn dfm_window(&mut self, ctx: &egui::Context) {
        if !self.dfm.show_window {
            return;
        }
        let mut open = self.dfm.show_window;
        let screen = ctx.content_rect();
        let width = (screen.width() * 0.62).clamp(620.0, 980.0);
        let height = (screen.height() * 0.78).clamp(480.0, 880.0);
        let active_rule_set = self.dfm.active_rule_set().ok();
        let mut actions: Vec<DfmUiAction> = Vec::new();
        let mut clear_highlight = false;
        egui::Window::new("DFM 分析")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(screen.center())
            .default_size([width, height])
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if ui.button("▶ 开始分析").clicked() {
                        actions.push(DfmUiAction::RunAnalysis);
                    }
                    if ui.small_button("清除高亮").clicked() {
                        clear_highlight = true;
                    }
                    if ui.small_button("清除着色").clicked() {
                        actions.push(DfmUiAction::SetOverlay(DfmOverlay::None));
                    }
                    ui.label(egui::RichText::new(&self.dfm.status).weak().small());
                });
                ui.separator();
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    self.dfm_config_section(ui);
                    ui.separator();
                    self.dfm_results_section(ui, &mut actions);
                    ui.separator();
                    self.dfm_rules_section(ui, active_rule_set.as_ref(), &mut actions);
                    if !self.dfm.notes.is_empty() {
                        ui.separator();
                        ui.label(egui::RichText::new("诊断").strong());
                        for note in &self.dfm.notes {
                            ui.label(egui::RichText::new(note).small().color(egui::Color32::from_rgb(240, 168, 56)));
                        }
                    }
                });
            });
        self.dfm.show_window = open;
        if clear_highlight {
            self.dfm_clear_selection_highlight();
        }
        for action in actions {
            match action {
                DfmUiAction::RunAnalysis => self.dfm_run_analysis(),
                DfmUiAction::Select(ri, row) => self.dfm_select_finding(ri, row),
                DfmUiAction::SetOverlay(overlay) => self.dfm_set_overlay(overlay),
                DfmUiAction::ToggleRule(id, enabled) => self.dfm_toggle_rule(&id, enabled),
                DfmUiAction::SetThreshold(id, value, unit) => self.dfm_set_rule_threshold(&id, value, &unit),
                DfmUiAction::SetSeverity(id, severity) => self.dfm_set_rule_severity(&id, severity),
                DfmUiAction::ImportRules => {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("规则包 (JSON/CSV)", &["json", "csv"])
                        .pick_file()
                    {
                        self.dfm_import_rule_pack(&path);
                    }
                }
                DfmUiAction::SaveRules => {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("规则包 (JSON)", &["json"])
                        .set_file_name("dfm-rules.json")
                        .save_file()
                    {
                        self.dfm_save_rule_pack(&path);
                    }
                }
                DfmUiAction::RestoreRules => self.dfm_restore_builtin_rules(),
                DfmUiAction::ExportReport => {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("DFM 报告 (JSON)", &["json"])
                        .set_file_name("dfm-report.json")
                        .save_file()
                    {
                        self.dfm_export_report(&path);
                    }
                }
                DfmUiAction::SetProcess(process) => {
                    self.dfm.process = process;
                    self.ai.model_ready = None;
                    self.dfm.status = format!(
                        "已切换工艺为 {}（点击“开始分析”重新计算）",
                        DfmState::process_label(process)
                    );
                }
                DfmUiAction::SetRuleMode(mode) => {
                    self.dfm.rule_mode = mode;
                    if !self.dfm.rule_set_imported {
                        self.dfm.rule_set = None;
                        self.dfm.disabled_rules.clear();
                    }
                    self.dfm.status = format!("规则模式：{}（点击“开始分析”重新计算）", DfmState::rule_mode_label(mode));
                }
            }
        }
    }

    fn dfm_config_section(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new("分析配置（工艺 / 材料 / 设备 / 刀具 / 方向 / 阈值）")
            .default_open(false)
            .show(ui, |ui| {
                let mut process = self.dfm.process;
                ui.horizontal(|ui| {
                    ui.label("制造工艺");
                    egui::ComboBox::from_id_salt("dfm_process")
                        .selected_text(DfmState::process_label(process))
                        .width(150.0)
                        .show_ui(ui, |ui| {
                            for option in DfmState::PROCESSES {
                                ui.selectable_value(&mut process, option, DfmState::process_label(option));
                            }
                        });
                    if process != self.dfm.process {
                        self.dfm.process = process;
                        self.ai.model_ready = None;
                        self.dfm.status = format!(
                            "已切换工艺为 {}（点击“开始分析”重新计算）",
                            DfmState::process_label(process)
                        );
                    }
                    let mut rule_mode = self.dfm.rule_mode;
                    ui.label("规则模式");
                    egui::ComboBox::from_id_salt("dfm_rule_mode")
                        .selected_text(DfmState::rule_mode_label(rule_mode))
                        .width(160.0)
                        .show_ui(ui, |ui| {
                            for option in DfmState::RULE_MODES {
                                ui.selectable_value(&mut rule_mode, option, DfmState::rule_mode_label(option));
                            }
                        });
                    if rule_mode != self.dfm.rule_mode {
                        self.dfm.rule_mode = rule_mode;
                        if !self.dfm.rule_set_imported {
                            self.dfm.rule_set = None;
                            self.dfm.disabled_rules.clear();
                        }
                        self.dfm.status = format!(
                            "规则模式：{}（点击“开始分析”重新计算）",
                            DfmState::rule_mode_label(rule_mode)
                        );
                    }
                });
                if self.dfm.process == ManufacturingProcess::AdditiveManufacturing {
                    ui.horizontal(|ui| {
                        ui.label("增材工艺");
                        egui::ComboBox::from_id_salt("dfm_additive")
                            .selected_text(DfmState::additive_label(self.dfm.additive_process))
                            .width(120.0)
                            .show_ui(ui, |ui| {
                                for option in DfmState::ADDITIVE_PROCESSES {
                                    ui.selectable_value(&mut self.dfm.additive_process, option, DfmState::additive_label(option));
                                }
                            });
                    });
                }
                ui.horizontal(|ui| {
                    ui.label("材料");
                    ui.add(egui::TextEdit::singleline(&mut self.dfm.material).desired_width(140.0).hint_text("如 ABS / 6061-T6"));
                    ui.label("设备");
                    ui.add(egui::TextEdit::singleline(&mut self.dfm.equipment).desired_width(140.0).hint_text("如 DMG MORI DMU 50"));
                });
                ui.horizontal(|ui| {
                    ui.label("拔模/开模方向");
                    for value in &mut self.dfm.draft_dir {
                        ui.add(egui::DragValue::new(value).speed(0.05).range(-1.0..=1.0));
                    }
                    ui.label("增材构建方向");
                    for value in &mut self.dfm.build_dir {
                        ui.add(egui::DragValue::new(value).speed(0.05).range(-1.0..=1.0));
                    }
                });
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.dfm.tool_enabled, "刀具配置");
                    ui.add_enabled_ui(self.dfm.tool_enabled, |ui| {
                        ui.label("直径");
                        ui.add(egui::DragValue::new(&mut self.dfm.tool_diameter).speed(0.1).range(0.01..=200.0));
                        ui.label("刃长");
                        ui.add(egui::DragValue::new(&mut self.dfm.flute_length).speed(0.5).range(0.01..=500.0));
                        ui.label("柄径");
                        ui.add(egui::DragValue::new(&mut self.dfm.shank_diameter).speed(0.1).range(0.01..=200.0));
                        ui.label("柄长");
                        ui.add(egui::DragValue::new(&mut self.dfm.shank_length).speed(0.5).range(0.01..=500.0));
                    });
                });
                ui.horizontal(|ui| {
                    ui.label("最大搜索距离");
                    ui.add(egui::DragValue::new(&mut self.dfm.max_search_distance).speed(0.5).range(0.1..=5000.0));
                    ui.label("深孔 L/D");
                    ui.add(egui::DragValue::new(&mut self.dfm.deep_hole_ratio).speed(0.1).range(0.1..=100.0));
                    ui.label("孔边距");
                    ui.add(egui::DragValue::new(&mut self.dfm.min_hole_edge_distance).speed(0.1).range(0.01..=100.0));
                });
                ui.horizontal(|ui| {
                    ui.label("折弯半径比");
                    ui.add(egui::DragValue::new(&mut self.dfm.min_bend_radius_ratio).speed(0.05).range(0.05..=20.0));
                    ui.label("窄槽宽");
                    ui.add(egui::DragValue::new(&mut self.dfm.narrow_width).speed(0.1).range(0.01..=200.0));
                    ui.label("深宽比");
                    ui.add(egui::DragValue::new(&mut self.dfm.deep_ratio).speed(0.1).range(0.1..=50.0));
                    ui.label("方向采样");
                    ui.add(egui::DragValue::new(&mut self.dfm.orientation_samples).speed(1.0).range(1..=512));
                });
                ui.label(
                    egui::RichText::new(
                        "说明：所有应力、变形、缩水、翘曲类提示均为未经物理仿真的几何风险提示，不作为违规；阈值来源见规则包 source 字段。",
                    )
                    .weak()
                    .small(),
                );
            });
    }

    fn dfm_results_section(&mut self, ui: &mut egui::Ui, actions: &mut Vec<DfmUiAction>) {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("分析结果").strong());
            if self.dfm.results.is_empty() {
                ui.label(egui::RichText::new("尚无结果：点击“开始分析”").weak().small());
            } else {
                ui.label(
                    egui::RichText::new(format!(
                        "{} 个几何 · {} 项问题 · {} ms",
                        self.dfm.results.len(),
                        self.dfm.total_rows(),
                        self.dfm.last_elapsed_ms
                    ))
                    .weak()
                    .small(),
                );
            }
        });
        if self.dfm.results.is_empty() {
            return;
        }
        // Overlay legend
        if self.dfm.overlay != DfmOverlay::None {
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new(format!("着色：{}", self.dfm.overlay.label())).small());
                let legend: &[(&str, [f32; 3])] = match self.dfm.overlay {
                    DfmOverlay::Severity => &[
                        ("错误", severity_srgb(Severity::Error)),
                        ("警告", severity_srgb(Severity::Warning)),
                        ("提示", severity_srgb(Severity::Info)),
                    ],
                    DfmOverlay::Thickness => &[
                        ("<1mm", thickness_color(0.5)),
                        ("1-2", thickness_color(1.5)),
                        ("2-3", thickness_color(2.5)),
                        ("3-5", thickness_color(4.0)),
                        ("5-10", thickness_color(7.0)),
                        (">10", thickness_color(12.0)),
                    ],
                    DfmOverlay::Draft => &[
                        ("<0°", draft_color(-1.0)),
                        ("0-1°", draft_color(0.5)),
                        ("1-3°", draft_color(2.0)),
                        (">3°", draft_color(4.0)),
                    ],
                    DfmOverlay::Undercut => &[("无倒扣", ok_color(true)), ("倒扣", ok_color(false))],
                    DfmOverlay::ToolAccess => &[("可达", ok_color(true)), ("不可达", ok_color(false))],
                    DfmOverlay::None => &[],
                };
                for (label, color) in legend {
                    let (rect, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
                    ui.painter().rect_filled(rect, 2.0, egui::Color32::from_rgb((color[0] * 255.0) as u8, (color[1] * 255.0) as u8, (color[2] * 255.0) as u8));
                    ui.label(egui::RichText::new(*label).small());
                }
            });
        }
        for (result_index, result) in self.dfm.results.iter().enumerate() {
            let instance_text = if result.model_indices.len() > 1 {
                format!("{} 个实例（重复零件共享缓存）", result.model_indices.len())
            } else {
                format!("实例 #{}", result.model_indices.first().map(|i| i + 1).unwrap_or(0))
            };
            egui::CollapsingHeader::new(format!(
                "Geometry {} · {} 面（OCCT {}）· {} 项特征 · {} 个错误 / {} 个警告 / {} 个提示 · {} · {} ms",
                result.geometry_id.0,
                result.face_count,
                result.occt_face_count,
                result.features.len(),
                result.error_count(),
                result.warning_count(),
                result.info_count(),
                instance_text,
                result.analysis.report.analysis_time_ms
            ))
            .default_open(result_index == 0)
            .show(ui, |ui| {
                // Checks summary
                if !result.analysis.checks.is_empty() {
                    egui::CollapsingHeader::new(format!("检查项覆盖（{} 项）", result.analysis.checks.len()))
                        .default_open(false)
                        .show(ui, |ui| {
                            egui::Grid::new(format!("dfm_checks_{result_index}"))
                                .num_columns(5)
                                .striped(true)
                                .show(ui, |ui| {
                                    ui.label(egui::RichText::new("检查项").strong().small());
                                    ui.label(egui::RichText::new("状态").strong().small());
                                    ui.label(egui::RichText::new("规则违规").strong().small());
                                    ui.label(egui::RichText::new("工艺发现").strong().small());
                                    ui.label(egui::RichText::new("规则").strong().small());
                                    ui.end_row();
                                    for check in &result.analysis.checks {
                                        ui.label(egui::RichText::new(&check.label).small());
                                        ui.label(egui::RichText::new(status_label(check.status)).small());
                                        ui.label(egui::RichText::new(check.rule_violations.to_string()).small());
                                        ui.label(egui::RichText::new(check.findings.to_string()).small());
                                        ui.label(egui::RichText::new(check.rule_names.join(", ")).small());
                                        ui.end_row();
                                    }
                                });
                        });
                }
                // Key metrics (non face-level)
                let summary_metrics: Vec<(&String, &f64)> = result
                    .analysis
                    .metrics
                    .iter()
                    .filter(|(key, _)| !key.starts_with("face:") && !key.starts_with("feature:"))
                    .collect();
                if !summary_metrics.is_empty() {
                    egui::CollapsingHeader::new(format!("模型指标（{} 项）", summary_metrics.len()))
                        .default_open(false)
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                for (key, value) in summary_metrics {
                                    ui.label(egui::RichText::new(format!("{key} = {value:.3}")).small().monospace());
                                }
                            });
                        });
                }
                if !result.analysis.risk_hints.is_empty() {
                    egui::CollapsingHeader::new(format!("制造风险提示（{} 条，未经物理仿真）", result.analysis.risk_hints.len()))
                        .default_open(false)
                        .show(ui, |ui| {
                            for hint in &result.analysis.risk_hints {
                                ui.label(egui::RichText::new(hint).small().color(egui::Color32::from_rgb(240, 168, 56)));
                            }
                        });
                }
                for note in &result.notes {
                    ui.label(egui::RichText::new(note).small().color(egui::Color32::from_rgb(240, 168, 56)));
                }
                // Findings
                if result.rows.is_empty() {
                    ui.label(egui::RichText::new("未发现问题").weak().small());
                    return;
                }
                for (row_index, row) in result.rows.iter().enumerate() {
                    let selected = self.dfm.selected == Some((result_index, row_index));
                    let color = severity_color(row.severity);
                    let heading = format!(
                        "● {} [{}] {} — {} {} / 阈值 {} {}",
                        severity_label(row.severity),
                        if row.rule_based { "规则" } else if row.risk_hint { "风险提示" } else { "工艺" },
                        row.title,
                        row.attribute,
                        attr_text(&row.measured),
                        attr_text(&row.threshold),
                        row.unit
                    );
                    let response = ui.selectable_label(selected, egui::RichText::new(heading).color(color).small());
                    if response.clicked() {
                        actions.push(DfmUiAction::Select(result_index, row_index));
                    }
                    if selected {
                        ui.indent(format!("dfm_row_{result_index}_{row_index}"), |ui| {
                            ui.label(egui::RichText::new(&row.message).small());
                            if !row.suggestion.is_empty() {
                                ui.label(egui::RichText::new(format!("建议：{}", row.suggestion)).small().weak());
                            }
                            if !row.source.is_empty() {
                                ui.label(egui::RichText::new(format!("来源：{}", row.source)).small().weak());
                            }
                            let mut parts: Vec<String> = Vec::new();
                            if !row.face_ids.is_empty() {
                                parts.push(format!("面 {:?}", row.face_ids));
                            }
                            if !row.edge_ids.is_empty() {
                                parts.push(format!("边 {:?}", row.edge_ids));
                            }
                            if !row.feature_ids.is_empty() {
                                parts.push(format!("特征 {:?}", row.feature_ids));
                            }
                            if !parts.is_empty() {
                                ui.label(egui::RichText::new(parts.join(" · ")).small().weak());
                            }
                        });
                    }
                }
            });
        }
    }

    fn dfm_rules_section(
        &mut self,
        ui: &mut egui::Ui,
        active_rule_set: Option<&RuleSet>,
        actions: &mut Vec<DfmUiAction>,
    ) {
        let Some(set) = active_rule_set else {
            ui.label(egui::RichText::new("规则管理").strong());
            ui.label(
                egui::RichText::new("当前规则模式（自定义）没有规则包：请导入 JSON/CSV 规则包，或切换规则模式。")
                    .weak()
                    .small(),
            );
            ui.horizontal(|ui| {
                if ui.button("导入规则包").clicked() {
                    actions.push(DfmUiAction::ImportRules);
                }
                if ui.button("恢复内置规则").clicked() {
                    actions.push(DfmUiAction::RestoreRules);
                }
            });
            return;
        };
        let conflicts = rules::detect_rule_conflicts(set);
        let disabled = self.dfm.disabled_rules.len();
        egui::CollapsingHeader::new(format!(
            "规则管理 · {}（{} 条规则 · {} 项冲突{}）",
            set.name,
            set.rules.len(),
            conflicts.len(),
            if disabled > 0 { format!(" · {disabled} 条已停用") } else { String::new() }
        ))
        .default_open(false)
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("导入规则包 (JSON/CSV)").clicked() {
                    actions.push(DfmUiAction::ImportRules);
                }
                if ui.small_button("保存规则包").clicked() {
                    actions.push(DfmUiAction::SaveRules);
                }
                if ui.small_button("恢复内置").clicked() {
                    actions.push(DfmUiAction::RestoreRules);
                }
                if ui.small_button("导出报告").clicked() {
                    actions.push(DfmUiAction::ExportReport);
                }
                ui.checkbox(&mut self.dfm.rule_filter_process, "仅当前工艺");
                ui.add(egui::TextEdit::singleline(&mut self.dfm.rule_search).desired_width(130.0).hint_text("搜索规则"));
            });
            if !self.dfm.rule_status.is_empty() {
                ui.label(egui::RichText::new(&self.dfm.rule_status).small().weak());
            }
            for conflict in &conflicts {
                ui.label(
                    egui::RichText::new(format!(
                        "冲突 {}：{} vs {}（{}）",
                        conflict.kind_text(),
                        conflict.rule_ids[0],
                        conflict.rule_ids[1],
                        conflict.description
                    ))
                    .small()
                    .color(egui::Color32::from_rgb(240, 168, 56)),
                );
            }
            let search = self.dfm.rule_search.to_lowercase();
            egui::ScrollArea::vertical().max_height(320.0).auto_shrink([false, false]).show(ui, |ui| {
                for rule in &set.rules {
                    if self.dfm.rule_filter_process && rule.process != self.dfm.process {
                        continue;
                    }
                    if !search.is_empty()
                        && !rule.name.to_lowercase().contains(&search)
                        && !rule.rule_id.to_lowercase().contains(&search)
                    {
                        continue;
                    }
                    let mut enabled = !self.dfm.disabled_rules.contains(&rule.rule_id);
                    let changed = ui
                        .checkbox(&mut enabled, egui::RichText::new(&rule.name).small())
                        .on_hover_text(format!(
                            "{}\n工艺：{}\n来源：{}\n版本：{} · 审核：{}",
                            rule.rule_id,
                            DfmState::process_label(rule.process),
                            rule.source,
                            rule.version,
                            rule.review_status
                        ));
                    if changed.changed() {
                        actions.push(DfmUiAction::ToggleRule(rule.rule_id.clone(), enabled));
                    }
                    ui.horizontal(|ui| {
                        ui.add_space(18.0);
                        ui.label(
                            egui::RichText::new(format!(
                                "{} {} {} {}",
                                rule.condition.attribute,
                                rule.condition.operator.as_str(),
                                attr_text(&Some(rule.condition.threshold.clone())),
                                rule.condition.unit
                            ))
                            .small()
                            .monospace(),
                        );
                        if let Some(number) = attr_number(&rule.condition.threshold) {
                            let unit = rule.condition.unit.clone();
                            let mut value = number;
                            let response = ui.add(
                                egui::DragValue::new(&mut value)
                                    .speed(0.05)
                                    .range(-1.0e6..=1.0e6)
                                    .prefix("阈值 "),
                            );
                            if response.changed() && (value - number).abs() > 1.0e-12 {
                                actions.push(DfmUiAction::SetThreshold(
                                    rule.rule_id.clone(),
                                    value,
                                    unit,
                                ));
                            }
                        }
                        let mut severity = rule.severity;
                        egui::ComboBox::from_id_salt(format!("dfm_rule_sev_{}", rule.rule_id))
                            .selected_text(egui::RichText::new(severity_label(severity)).small().color(severity_color(severity)))
                            .width(64.0)
                            .show_ui(ui, |ui| {
                                for option in [Severity::Error, Severity::Warning, Severity::Info] {
                                    ui.selectable_value(&mut severity, option, severity_label(option));
                                }
                            });
                        if severity != rule.severity {
                            actions.push(DfmUiAction::SetSeverity(rule.rule_id.clone(), severity));
                        }
                    });
                }
            });
        });
    }
}

enum DfmUiAction {
    RunAnalysis,
    Select(usize, usize),
    SetOverlay(DfmOverlay),
    ToggleRule(String, bool),
    SetThreshold(String, f64, String),
    SetSeverity(String, Severity),
    ImportRules,
    SaveRules,
    RestoreRules,
    ExportReport,
    #[allow(dead_code)]
    SetProcess(ManufacturingProcess),
    #[allow(dead_code)]
    SetRuleMode(RuleMode),
}

fn severity_rank_from_srgb(color: [f32; 3]) -> u8 {
    let error = severity_srgb(Severity::Error);
    let warning = severity_srgb(Severity::Warning);
    let info = severity_srgb(Severity::Info);
    let close = |a: [f32; 3], b: [f32; 3]| (a[0] - b[0]).abs() < 1.0e-3 && (a[1] - b[1]).abs() < 1.0e-3 && (a[2] - b[2]).abs() < 1.0e-3;
    if close(color, error) {
        0
    } else if close(color, warning) {
        1
    } else if close(color, info) {
        2
    } else {
        3
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_ir::topology::{
        BRepEdge, BRepVertex, Curve2D, Direction3, EdgeOnFace, ParameterRange, ParameterRange2D,
        Point2, Point3, WireRole,
    };

    fn cube_brep() -> BRepTopology {
        let verts: [(u64, [f64; 3]); 8] = [
            (1, [0.0, 0.0, 0.0]),
            (2, [20.0, 0.0, 0.0]),
            (3, [20.0, 10.0, 0.0]),
            (4, [0.0, 10.0, 0.0]),
            (5, [0.0, 0.0, 4.0]),
            (6, [20.0, 0.0, 4.0]),
            (7, [20.0, 10.0, 4.0]),
            (8, [0.0, 10.0, 4.0]),
        ];
        let vertices: Vec<BRepVertex> = verts
            .iter()
            .map(|(id, p)| BRepVertex { id: IrTopologyId(*id), point: Point3(*p), tolerance: 1.0e-6 })
            .collect();
        let edge_defs: [(u64, [f64; 3], [f64; 3]); 12] = [
            (1, [0.0, 0.0, 0.0], [20.0, 0.0, 0.0]),
            (2, [20.0, 0.0, 0.0], [20.0, 10.0, 0.0]),
            (3, [20.0, 10.0, 0.0], [0.0, 10.0, 0.0]),
            (4, [0.0, 10.0, 0.0], [0.0, 0.0, 0.0]),
            (5, [0.0, 0.0, 4.0], [20.0, 0.0, 4.0]),
            (6, [20.0, 0.0, 4.0], [20.0, 10.0, 4.0]),
            (7, [20.0, 10.0, 4.0], [0.0, 10.0, 4.0]),
            (8, [0.0, 10.0, 4.0], [0.0, 0.0, 4.0]),
            (9, [0.0, 0.0, 0.0], [0.0, 0.0, 4.0]),
            (10, [20.0, 0.0, 0.0], [20.0, 0.0, 4.0]),
            (11, [20.0, 10.0, 0.0], [20.0, 10.0, 4.0]),
            (12, [0.0, 10.0, 0.0], [0.0, 10.0, 4.0]),
        ];
        let edges: Vec<BRepEdge> = edge_defs
            .iter()
            .map(|(id, a, b)| BRepEdge {
                id: IrTopologyId(*id),
                vertices: vec![],
                curve: CurveGeometry::Line {
                    origin: Point3(*a),
                    direction: Direction3([b[0] - a[0], b[1] - a[1], b[2] - a[2]]),
                },
                range: ParameterRange { start: 0.0, end: 1.0 },
                orientation: Orientation::Forward,
                tolerance: 1.0e-6,
                is_closed: false,
            })
            .collect();
        let pcurve = |edge: u64| EdgeOnFace {
            edge: IrTopologyId(edge),
            curve: Curve2D::Line { origin: Point2([0.0, 0.0]), direction: Point2([1.0, 0.0]) },
            range: ParameterRange2D { start: 0.0, end: 1.0 },
            orientation: Orientation::Forward,
        };
        let face = |id: u64, origin: [f64; 3], normal: [f64; 3], edge_ids: &[u64]| BRepFace {
            id: IrTopologyId(id),
            wires: vec![],
            wire_roles: vec![],
            edge_curves: edge_ids.iter().map(|e| pcurve(*e)).collect(),
            uv_bounds: None,
            u_periodic: false,
            v_periodic: false,
            surface: SurfaceGeometry::Plane { origin: Point3(origin), normal: Direction3(normal) },
            orientation: Orientation::Forward,
            tolerance: 1.0e-6,
            material_index: None,
        };
        let faces = vec![
            face(1, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0], &[1, 2, 3, 4]),
            face(2, [0.0, 0.0, 4.0], [0.0, 0.0, 1.0], &[5, 6, 7, 8]),
            face(3, [0.0, 0.0, 0.0], [0.0, -1.0, 0.0], &[1, 5, 9, 10]),
            face(4, [0.0, 10.0, 0.0], [0.0, 1.0, 0.0], &[3, 7, 11, 12]),
            face(5, [0.0, 0.0, 0.0], [-1.0, 0.0, 0.0], &[4, 8, 9, 12]),
            face(6, [20.0, 0.0, 0.0], [1.0, 0.0, 0.0], &[2, 6, 10, 11]),
        ];
        let _ = WireRole::Unknown;
        BRepTopology {
            vertices,
            edges,
            wires: vec![],
            loops: vec![],
            coedges: vec![],
            faces,
            shells: vec![],
            solids: vec![],
            regions: vec![],
            bodies: vec![],
            compounds: vec![],
        }
    }

    fn cube_occt_maps(solid: &Solid) -> (HashMap<IrTopologyId, u64>, HashMap<IrTopologyId, u64>) {
        let mut face_to_occt = HashMap::new();
        for face in solid.iter_face() {
            let c = face.center();
            let id = if c.z.abs() < 1.0e-6 {
                1
            } else if (c.z - 4.0).abs() < 1.0e-6 {
                2
            } else if c.y.abs() < 1.0e-6 {
                3
            } else if (c.y - 10.0).abs() < 1.0e-6 {
                4
            } else if c.x.abs() < 1.0e-6 {
                5
            } else {
                6
            };
            face_to_occt.insert(ir_id(id), face.id());
        }
        let mut edge_to_occt = HashMap::new();
        for edge in solid.iter_edge() {
            let m = (edge.start_point() + edge.end_point()) * 0.5;
            let key = (m.x.round() as i64, m.y.round() as i64, m.z.round() as i64);
            let id = match key {
                (10, 0, 0) => 1,
                (20, 5, 0) => 2,
                (10, 10, 0) => 3,
                (0, 5, 0) => 4,
                (10, 0, 4) => 5,
                (20, 5, 4) => 6,
                (10, 10, 4) => 7,
                (0, 5, 4) => 8,
                (0, 0, 2) => 9,
                (20, 0, 2) => 10,
                (20, 10, 2) => 11,
                (0, 10, 2) => 12,
                _ => continue,
            };
            edge_to_occt.insert(ir_id(id), edge.id());
        }
        (face_to_occt, edge_to_occt)
    }

    #[test]
    fn feature_kind_mapping_covers_quiddity_families() {
        assert_eq!(feature_kind_of_family("hole_through"), FeatureKind::Hole);
        assert_eq!(feature_kind_of_family("native_counterbore"), FeatureKind::Hole);
        assert_eq!(feature_kind_of_family("recess_rectangular_pocket"), FeatureKind::Pocket);
        assert_eq!(feature_kind_of_family("slot_through"), FeatureKind::Slot);
        assert_eq!(feature_kind_of_family("fillet_concave"), FeatureKind::Fillet);
        assert_eq!(feature_kind_of_family("chamfer_turned"), FeatureKind::Chamfer);
        assert_eq!(feature_kind_of_family("bend_line"), FeatureKind::Bend);
        assert_eq!(feature_kind_of_family("boss_round"), FeatureKind::Boss);
        assert_eq!(feature_kind_of_family("interior_void"), FeatureKind::Cavity);
        assert_eq!(feature_kind_of_family("unknown_family"), FeatureKind::Other);
    }

    #[test]
    fn attribute_map_converts_scalars_only() {
        let value = serde_json::json!({
            "diameter": 8.0,
            "count": 2,
            "through": true,
            "bottom": "flat",
            "profile": [{"side": "left"}],
            "nested": {"a": 1}
        });
        let map = attribute_map_from_json(&value);
        assert_eq!(map.get("diameter"), Some(&AttributeValue::Float(8.0)));
        assert_eq!(map.get("count"), Some(&AttributeValue::Int(2)));
        assert_eq!(map.get("through"), Some(&AttributeValue::Bool(true)));
        assert_eq!(map.get("bottom"), Some(&AttributeValue::String("flat".into())));
        assert!(!map.contains_key("profile"));
        assert!(!map.contains_key("nested"));
    }

    #[test]
    fn cube_adapter_answers_exact_queries_and_runs_process_analysis() {
        let brep = cube_brep();
        let solid = Solid::cube(DVec3::new(0.0, 0.0, 0.0), DVec3::new(20.0, 10.0, 4.0));
        let (face_to_occt, edge_to_occt) = cube_occt_maps(&solid);
        assert_eq!(face_to_occt.len(), 6);
        assert_eq!(edge_to_occt.len(), 12);
        let solids = vec![solid];
        let adapter = DfmBrep::new(&brep, &solids, &face_to_occt, &edge_to_occt, None, &[]);
        assert_eq!(adapter.face_ids().len(), 6);
        assert_eq!(adapter.occt_face_count, 6);

        let bottom = adapter.face_properties(TopologyId(1)).unwrap();
        assert!((bottom.area - 200.0).abs() < 1.0e-6, "bottom area {}", bottom.area);
        assert!(bottom.normal.z < -0.999, "bottom normal {:?}", bottom.normal);
        assert!(bottom.centroid.z.abs() < 1.0e-6);
        assert_eq!(bottom.surface_kind, SurfaceKind::Plane);
        let side = adapter.face_properties(TopologyId(6)).unwrap();
        assert!((side.area - 40.0).abs() < 1.0e-6, "side area {}", side.area);
        assert!(side.normal.x > 0.999, "side normal {:?}", side.normal);
        assert!(!bottom.reversed);

        let bbox = adapter.bounding_box().unwrap();
        let size = bbox.size();
        assert!((size.x - 20.0).abs() < 1.0e-6 && (size.y - 10.0).abs() < 1.0e-6 && (size.z - 4.0).abs() < 1.0e-6);
        assert!(adapter.contains_point(Vec3::new(10.0, 5.0, 2.0)));
        assert!(!adapter.contains_point(Vec3::new(25.0, 5.0, 2.0)));

        // Bidirectional thickness ray: inward hits the opposite face, outward hits nothing.
        let hits = adapter.cast_ray(bottom.centroid, Vec3::new(0.0, 0.0, 1.0), 50.0);
        assert_eq!(hits.len(), 1, "hits {hits:?}");
        assert_eq!(hits[0].face, TopologyId(2));
        assert!((hits[0].distance - 4.0).abs() < 1.0e-6);
        assert!(adapter.cast_ray(bottom.centroid, bottom.normal, 50.0).is_empty());

        // Adjacency from cad-IR edge incidence.
        assert_eq!(
            adapter.face_neighbors(TopologyId(1)),
            vec![TopologyId(3), TopologyId(4), TopologyId(5), TopologyId(6)]
        );
        assert_eq!(adapter.shared_edges(TopologyId(1), TopologyId(3)), vec![TopologyId(1)]);
        assert_eq!(adapter.shared_edges(TopologyId(1), TopologyId(4)), vec![TopologyId(3)]);

        // Edge length, endpoints and convex dihedral from OCCT + cad-IR faces.
        let edge = adapter.edge_properties(TopologyId(1)).unwrap();
        assert!((edge.length - 20.0).abs() < 1.0e-6, "edge length {}", edge.length);
        assert_eq!(edge.dihedral, DihedralKind::Convex);
        assert_eq!(edge.adjacent_faces, vec![TopologyId(1), TopologyId(3)]);
        assert_eq!(edge.curve_kind, CurveKind::Line);
        let endpoints = adapter.edge_endpoints(TopologyId(1)).unwrap();
        assert!((endpoints.0.distance(endpoints.1) - 20.0).abs() < 1.0e-6);
        for id in 1..=12 {
            let e = adapter.edge_properties(TopologyId(id)).unwrap();
            assert_eq!(e.dihedral, DihedralKind::Convex, "edge {id} adjacent {:?} len {}", e.adjacent_faces, e.length);
        }

        // End-to-end DFM-rs process analysis on the adapter (no host mesh needed).
        let context = AnalysisContext::for_process(ManufacturingProcess::CncMachining);
        let provider = DfmFeatures { features: vec![] };
        let input = dfm_rs::DfmInput::new("cube", &adapter, &provider, &context);
        let analysis = dfm_rs::analyze_process(&input).expect("cube analysis succeeds");
        let top_thickness = analysis.metrics.get("face:2:local_thickness").copied().expect("top thickness measured");
        assert!((top_thickness - 4.0).abs() < 1.0e-6, "top thickness {top_thickness}");
        let side_thickness = analysis.metrics.get("face:5:local_thickness").copied().expect("side thickness measured");
        assert!((side_thickness - 20.0).abs() < 1.0e-6, "side thickness {side_thickness}");
        assert_eq!(analysis.checks.len(), 9, "CNC checklist items");
        assert_eq!(analysis.report.summary.checked_entities, 6, "six faces evaluated");
        // Every finding row must keep a valid original face reference when present.
        let rows = build_rows(&analysis);
        assert!(rows.iter().all(|r| r.face_ids.iter().all(|id| (1..=6).contains(id))));
    }

    #[test]
    fn dfm_state_context_filters_disabled_rules_and_validates_custom_mode() {
        let mut state = DfmState::default();
        let context = state.build_context().unwrap();
        assert!(context.rule_set.is_none());
        assert_eq!(context.process, ManufacturingProcess::CncMachining);
        let full = state.active_rule_set().unwrap();
        assert_eq!(full.rules.len(), 45);
        let removed = full.rules[0].rule_id.clone();
        state.disabled_rules.insert(removed.clone());
        let context = state.build_context().unwrap();
        let filtered = context.rule_set.expect("disabled rule materialises a rule set");
        assert_eq!(filtered.rules.len(), 44);
        assert!(!filtered.rules.iter().any(|r| r.rule_id == removed));
        state.rule_mode = RuleMode::Custom;
        state.disabled_rules.clear();
        assert!(state.build_context().is_err(), "custom mode without a pack must fail");
        state.rule_set = Some(full);
        assert!(state.build_context().is_ok(), "custom mode with an imported pack is valid");
        // Overlay colour helpers.
        assert!(thickness_color(0.5)[0] > thickness_color(12.0)[0]);
        assert!(draft_color(-1.0)[0] > draft_color(4.0)[0]);
        assert_eq!(attr_text(&Some(AttributeValue::Float(0.5))), "0.5");
        assert_eq!(attr_text(&None), "—");
        assert_eq!(severity_rank_from_srgb(severity_srgb(Severity::Warning)), 1);
    }

    #[test]
    fn candidate_summary_reads_process_analysis_notes() {
        let brep = cube_brep();
        let solids = vec![Solid::cube(DVec3::new(0.0, 0.0, 0.0), DVec3::new(20.0, 10.0, 4.0))];
        let (face_to_occt, edge_to_occt) = cube_occt_maps(&solids[0]);
        let adapter = DfmBrep::new(&brep, &solids, &face_to_occt, &edge_to_occt, None, &[]);
        let context = AnalysisContext::for_process(ManufacturingProcess::SheetMetal);
        let provider = DfmFeatures { features: vec![] };
        let input = dfm_rs::DfmInput::new("sheet", &adapter, &provider, &context);
        let mut analysis = dfm_rs::analyze_process(&input).expect("sheet analysis succeeds");
        analysis.metrics.insert("process:sheet_metal:candidate_kind".into(), 1.0);
        analysis.metrics.insert("process:sheet_metal:measured_thickness_mm".into(), 3.0);
        analysis.metrics.insert("process:sheet_metal:verified_bend_count".into(), 8.0);
        analysis.notes.push(
            "制造类型候选（确定性几何推断，非 AI 预测）：SheetMetal；consistent gauge with transition-verified bends on analytic faces".into()
        );
        let make_result = |analysis: ProcessAnalysis, adapter_notes: Vec<String>| DfmGeometryResult {
            geometry_id: cad_ir::GeometryId(1),
            model_indices: vec![0],
            signature: String::new(),
            face_count: 6,
            occt_face_count: 6,
            faces: vec![],
            features: vec![],
            analysis,
            rows: vec![],
            notes: adapter_notes,
        };
        // Adapter notes alone are not the deterministic verdict.
        let mut no_candidate = analysis.clone();
        no_candidate.metrics.clear();
        no_candidate.notes.clear();
        assert!(dfm_manufacturing_candidate_summary(&[make_result(
            no_candidate,
            vec!["制造类型候选（确定性几何推断，非 AI 预测）：SheetMetal".into()]
        )]).is_none());
        let summary = dfm_manufacturing_candidate_summary(&[
            make_result(analysis.clone(), vec![]),
            make_result({
                let mut undetermined = analysis.clone();
                undetermined.metrics.insert("process:sheet_metal:candidate_kind".into(), 0.0);
                undetermined
            }, vec![]),
        ]).expect("candidate summary from ProcessAnalysis");
        assert!(summary.contains("确定性制造类型候选：钣金"), "{summary}");
        assert!(summary.contains("钣金 1"), "{summary}");
        assert!(summary.contains("证据不足 1"), "{summary}");
        assert!(summary.contains("实测板厚 3.000 mm"), "{summary}");
        assert!(summary.contains("验证折弯合计 16 处（中位 8 处/几何）"), "{summary}");
        assert!(summary.contains("非 AI 预测"), "{summary}");
    }
}
