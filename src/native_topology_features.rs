//! Native topology-feature publication from the existing CAD-IR AAG.
//! This is the first direct feature migration slice. It does not infer
//! manufacturing meaning from a mesh or from a face name.
use serde_json::json;
use cad_ir::GeometryId;
use cad_ir::topology::{BRepTopology, WireRole};
use crate::native_feature_document::{EvidenceStatus, FeatureDocument, FeatureRecord, RecognitionEvidence};
use crate::topology::brep_aag::{AnalyticSurface, BrepAag, SurfaceKind, CurveKind, EdgeTopology};
use crate::topology::EdgeAdjacencyKind;
use cad_ir::topology::TopologyId;

fn surface_kind(kind: SurfaceKind) -> &'static str {
    match kind {
        SurfaceKind::Plane => "plane",
        SurfaceKind::Cylinder => "cylinder",
        SurfaceKind::Cone => "cone",
        SurfaceKind::Sphere => "sphere",
        SurfaceKind::Torus => "torus",
        SurfaceKind::BSpline => "bspline",
        SurfaceKind::Other => "other",
    }
}

fn analytic_value(surface: Option<AnalyticSurface>) -> serde_json::Value {
    match surface {
        Some(AnalyticSurface::Plane { origin, normal }) => json!({"origin":origin,"normal":normal}),
        Some(AnalyticSurface::Cylinder { origin, axis, radius }) => json!({"origin":origin,"axis":axis,"radius":radius}),
        Some(AnalyticSurface::Cone { origin, axis, semi_angle }) => json!({"origin":origin,"axis":axis,"semi_angle":semi_angle}),
        Some(AnalyticSurface::Sphere { center, radius }) => json!({"center":center,"radius":radius}),
        Some(AnalyticSurface::Torus { center, axis, major_radius, minor_radius }) => json!({"center":center,"axis":axis,"major_radius":major_radius,"minor_radius":minor_radius}),
        None => serde_json::Value::Null,
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]] }
fn norm(a: [f64; 3]) -> f64 { dot(a, a).sqrt() }
fn near(a: f64, b: f64, tolerance: f64) -> bool { (a - b).abs() <= tolerance }
fn parallel(a: [f64; 3], b: [f64; 3], tolerance: f64) -> bool { norm(cross(a, b)) <= tolerance }
fn perpendicular(a: [f64; 3], b: [f64; 3], tolerance: f64) -> bool { dot(a, b).abs() <= tolerance }
fn line_distance(origin_a: [f64; 3], axis_a: [f64; 3], origin_b: [f64; 3]) -> f64 {
    let delta = [origin_b[0]-origin_a[0], origin_b[1]-origin_a[1], origin_b[2]-origin_a[2]];
    norm(cross(delta, axis_a))
}

fn relation_record(
    id: u64,
    geometry_id: GeometryId,
    kind: &str,
    faces: Vec<TopologyId>,
    detail: &str,
) -> FeatureRecord {
    FeatureRecord {
        id, geometry_id, solid_id: None, family: "topology_relation".into(), kind: kind.into(),
        faces: faces.clone(), edges: Vec::new(), parameters: json!({"relation":kind}),
        parent: None, children: Vec::new(), status: EvidenceStatus::Verified,
        evidence: vec![RecognitionEvidence { rule: "aag.native_geometry_relation".into(), detail: detail.into(), faces, edges: Vec::new() }],
    }
}

/// Publish deterministic G01-G06 face geometry records from the existing AAG.
/// Each record retains its CAD-IR TopologyId and evidence status.
pub(crate) fn publish_topology_features(
    geometry_id: GeometryId,
    brep: &BRepTopology,
    graph: &BrepAag,
    topology_version: &str,
) -> Result<FeatureDocument, String> {
    let mut document = FeatureDocument::empty(geometry_id, topology_version);
    for (index, (face_id, attribute)) in graph.nodes().iter().enumerate() {
        let status = if attribute.analytic.is_some() {
            EvidenceStatus::Verified
        } else if matches!(attribute.surface, SurfaceKind::BSpline | SurfaceKind::Other) {
            EvidenceStatus::Partial
        } else {
            EvidenceStatus::Unsupported
        };
        let kind = surface_kind(attribute.surface).to_owned();
        let feature_id = (index as u64) + 1;
        document.features.push(FeatureRecord {
            id: feature_id,
            geometry_id,
            solid_id: attribute.solids.first().copied(),
            family: "topology_surface".into(),
            kind: kind.clone(),
            faces: vec![*face_id],
            edges: graph.face_edges(*face_id).to_vec(),
            parameters: json!({
                "surface": kind,
                "analytic": analytic_value(attribute.analytic),
                "periodic": attribute.periodic,
                "trim": {"outer":attribute.trim.outer,"inner":attribute.trim.inner,"unknown":attribute.trim.unknown,"open":attribute.trim.open},
                "closed_solid": attribute.closed_solid,
                "solids": attribute.solids.iter().map(|id|id.0).collect::<Vec<_>>()
            }),
            parent: None,
            children: Vec::new(),
            status,
            evidence: vec![RecognitionEvidence {
                rule: "aag.face.surface_attributes".into(),
                detail: "属性来自 CAD-IR B-Rep AAG 面节点，未使用网格或名称推断".into(),
                faces: vec![*face_id],
                edges: graph.face_edges(*face_id).to_vec(),
            }],
        });
        document.face_ownership.insert(*face_id, "topology_surface".into());
    }
    let mut next_id = document.features.len() as u64 + 1;
    for (edge_id, attribute) in graph.edges() {
        let curve = match attribute.curve { CurveKind::Line=>"line", CurveKind::Circle=>"circle", CurveKind::Ellipse=>"ellipse", CurveKind::BSpline=>"bspline", CurveKind::Other=>"other" };
        let topology = match attribute.topology { EdgeTopology::Boundary=>"boundary", EdgeTopology::Seam=>"seam", EdgeTopology::Manifold=>"manifold", EdgeTopology::NonManifold=>"non_manifold", EdgeTopology::Ambiguous=>"ambiguous", EdgeTopology::Unreferenced=>"unreferenced" };
        let status = if attribute.analytic_valid { EvidenceStatus::Verified } else { EvidenceStatus::Partial };
        document.features.push(FeatureRecord {
            id: next_id, geometry_id, solid_id: None, family: "topology_edge".into(), kind: curve.into(),
            faces: attribute.faces.clone(), edges: vec![*edge_id], parameters: json!({"curve":curve,"topology":topology,"degenerate":attribute.degenerate,"closed":attribute.closed,"analytic_valid":attribute.analytic_valid}),
            parent: None, children: Vec::new(), status,
            evidence: vec![RecognitionEvidence { rule: "aag.edge.attributes".into(), detail: "边类型、流形状态和退化状态来自 CAD-IR AAG".into(), faces: attribute.faces.clone(), edges: vec![*edge_id] }],
        });
        next_id += 1;
    }
    for ((left, right), shared_edges) in graph.pairs() {
        let adjacency = graph.pair_kind(*left, *right);
        let (kind, status) = match adjacency { EdgeAdjacencyKind::Convex=>("convex",EvidenceStatus::Verified), EdgeAdjacencyKind::Concave=>("concave",EvidenceStatus::Verified), EdgeAdjacencyKind::Smooth=>("smooth",EvidenceStatus::Verified), EdgeAdjacencyKind::Unknown=>("unknown",EvidenceStatus::Partial) };
        document.features.push(FeatureRecord {
            id: next_id, geometry_id, solid_id: None, family: "topology_face_pair".into(), kind: kind.into(),
            faces: vec![*left, *right], edges: shared_edges.clone(), parameters: json!({"adjacency":kind,"shared_edges":shared_edges.iter().map(|id|id.0).collect::<Vec<_>>()}),
            parent: None, children: Vec::new(), status,
            evidence: vec![RecognitionEvidence { rule: "aag.face_pair.adjacency".into(), detail: "同一对面保留全部共享 Edge，未合并多条邻接边".into(), faces: vec![*left,*right], edges: shared_edges.clone() }],
        });
        next_id += 1;
    }
    let edge_for_coedge = |coedge: TopologyId| brep.coedges.iter().find(|item| item.id == coedge).map(|item| item.edge);
    for boundary in &brep.loops {
        let kind = match (boundary.role, boundary.is_closed) {
            (WireRole::Outer, true) => "outer",
            (WireRole::Inner, true) => "inner",
            (_, false) => "open",
            (WireRole::Unknown, true) => "unknown",
        };
        let edges = boundary.coedges.iter().filter_map(|id| edge_for_coedge(*id)).collect::<Vec<_>>();
        document.features.push(FeatureRecord {
            id: next_id, geometry_id, solid_id: None, family: "topology_loop".into(), kind: kind.into(),
            faces: vec![boundary.face], edges: edges.clone(), parameters: json!({"role":kind,"closed":boundary.is_closed}),
            parent: None, children: Vec::new(), status: if boundary.is_closed { EvidenceStatus::Verified } else { EvidenceStatus::Partial },
            evidence: vec![RecognitionEvidence { rule: "aag.loop.role".into(), detail: "Loop role 和闭合状态来自 CAD-IR 原始拓扑".into(), faces: vec![boundary.face], edges }],
        });
        next_id += 1;
    }
    let faces = graph.nodes().iter().collect::<Vec<_>>();
    for left_index in 0..faces.len() {
        for right_index in (left_index + 1)..faces.len() {
            let (left_id, left) = faces[left_index];
            let (right_id, right) = faces[right_index];
            let Some(left_surface) = left.analytic else { continue };
            let Some(right_surface) = right.analytic else { continue };
            let pair = vec![*left_id, *right_id];
            match (left_surface, right_surface) {
                (AnalyticSurface::Plane { origin: a_origin, normal: a_normal }, AnalyticSurface::Plane { origin: b_origin, normal: b_normal }) => {
                    if parallel(a_normal, b_normal, 1.0e-7) {
                        let offset = dot([b_origin[0]-a_origin[0], b_origin[1]-a_origin[1], b_origin[2]-a_origin[2]], a_normal);
                        if near(offset, 0.0, 1.0e-7) { document.features.push(relation_record(next_id, geometry_id, "coplanar", pair.clone(), "两个解析平面法向平行且原点位于同一平面")); next_id += 1; }
                        else { document.features.push(relation_record(next_id, geometry_id, "parallel_planes", pair.clone(), "两个解析平面法向平行")); next_id += 1; }
                    } else if perpendicular(a_normal, b_normal, 1.0e-7) { document.features.push(relation_record(next_id, geometry_id, "perpendicular_planes", pair.clone(), "两个解析平面法向垂直")); next_id += 1; }
                }
                (AnalyticSurface::Cylinder { origin: a_origin, axis: a_axis, radius: a_radius }, AnalyticSurface::Cylinder { origin: b_origin, axis: b_axis, radius: b_radius }) => {
                    if parallel(a_axis, b_axis, 1.0e-7) {
                        let distance = line_distance(a_origin, a_axis, b_origin);
                        if near(distance, 0.0, 1.0e-7) {
                            let kind = if near(a_radius, b_radius, 1.0e-7) { "coaxial_same_diameter" } else { "coaxial" };
                            document.features.push(relation_record(next_id, geometry_id, kind, pair.clone(), "两个圆柱面轴线共线，半径由解析载体核验")); next_id += 1;
                        } else { document.features.push(relation_record(next_id, geometry_id, "parallel_axes", pair.clone(), "两个圆柱面轴线平行但不共线")); next_id += 1; }
                    } else if perpendicular(a_axis, b_axis, 1.0e-7) { document.features.push(relation_record(next_id, geometry_id, "perpendicular_axes", pair.clone(), "两个圆柱面轴线方向垂直")); next_id += 1; }
                }
                (AnalyticSurface::Cylinder { axis, .. }, AnalyticSurface::Plane { normal, .. })
                | (AnalyticSurface::Plane { normal, .. }, AnalyticSurface::Cylinder { axis, .. }) => {
                    if parallel(axis, normal, 1.0e-7) { document.features.push(relation_record(next_id, geometry_id, "axis_normal_to_plane", pair.clone(), "圆柱轴线与平面法向平行")); next_id += 1; }
                    else if perpendicular(axis, normal, 1.0e-7) { document.features.push(relation_record(next_id, geometry_id, "axis_parallel_to_plane", pair.clone(), "圆柱轴线与平面法向垂直")); next_id += 1; }
                }
                _ => {}
            }
        }
    }
    for (face_id, attribute) in graph.nodes() {
        if attribute.closed_solid && attribute.solids.is_empty() {
            document.features.push(relation_record(next_id, geometry_id, "solid_integrity_warning", vec![*face_id], "面标记为闭合实体但没有 Solid 所有者，保留为完整性诊断")); next_id += 1;
        }
        if attribute.surface == SurfaceKind::BSpline {
            document.features.push(relation_record(next_id, geometry_id, "freeform_surface_region", vec![*face_id], "B-Spline 面作为自由曲面区域保留，不推断加工语义")); next_id += 1;
        }
    }
    for solid in &brep.solids {
        let faces_in_solid = graph.nodes().iter().filter(|(_, attr)| attr.solids.contains(&solid.id)).map(|(id, _)| *id).collect::<Vec<_>>();
        if !faces_in_solid.is_empty() { document.features.push(relation_record(next_id, geometry_id, "solid_integrity", faces_in_solid, "Solid 面归属来自 CAD-IR AAG，未用遍历顺序猜测")); next_id += 1; }
    }
    document.validate()?;
    Ok(document)
}

#[allow(dead_code)]
fn _topology_id_is_stable(id: TopologyId) -> bool { id.0 != 0 }
