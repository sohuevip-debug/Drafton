//! Exact B-rep topology/geometric feature extraction for drawing preparation.
//! This module consumes CAD-IR B-rep entities only. It never reads tessellation.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use crate::topology::brep_aag::{BrepAag,EdgeTopology};

use cad_ir::topology::{
    BRepTopology, CurveGeometry, Point3, SurfaceGeometry, TopologyId,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum TopoGeomFeatureKind {
    Vertex,
    Shell,
    Solid,
    Region,
    Body,
    Compound,
    PlaneFace,
    CylinderFace,
    ConeFace,
    SphereFace,
    TorusFace,
    BSplineFace,
    OtherSurfaceFace,
    LineEdge,
    CircleEdge,
    EllipseEdge,
    BSplineEdge,
    OtherCurveEdge,
    OuterLoop,
    InnerLoop,
    OpenLoop,
    ClosedWire,
    OpenWire,
    BoundaryEdge,
    SeamEdge,
    ManifoldEdge,
    NonManifoldEdge,
    ConvexEdge,
    ConcaveEdge,
    SmoothEdge,
    UnknownDihedralEdge,
    CoaxialFaces,
    CoplanarFaces,
    ParallelFaces,
    PerpendicularFaces,
    ParallelAxes,
    PerpendicularAxes,
    AxisParallelToPlane,
    AxisNormalToPlane,
    FilletTransitionFace,
    ChamferTransitionFace,
    VerifiedFilletFace,
    VerifiedChamferFace,
    ContinuousFilletGroup,
    ContinuousChamferGroup,
    ParallelWallRecessCandidate,
    TransitionJunctionCandidate,
}

impl TopoGeomFeatureKind {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Vertex => "顶点",
            Self::Shell => "Shell 壳体",
            Self::Solid => "Solid 实体",
            Self::Region => "Region 区域",
            Self::Body => "Body 体",
            Self::Compound => "Compound 复合体",
            Self::PlaneFace => "平面",
            Self::CylinderFace => "圆柱面",
            Self::ConeFace => "圆锥面",
            Self::SphereFace => "球面",
            Self::TorusFace => "环面",
            Self::BSplineFace => "B-spline 曲面",
            Self::OtherSurfaceFace => "其他曲面",
            Self::LineEdge => "直线边",
            Self::CircleEdge => "圆/圆弧边",
            Self::EllipseEdge => "椭圆边",
            Self::BSplineEdge => "B-spline 曲线边",
            Self::OtherCurveEdge => "其他曲线边",
            Self::OuterLoop => "外边界环",
            Self::InnerLoop => "内边界环",
            Self::OpenLoop => "开放边界环",
            Self::ClosedWire => "闭合 Wire",
            Self::OpenWire => "开放 Wire",
            Self::BoundaryEdge => "边界边",
            Self::SeamEdge => "周期缝边",
            Self::ManifoldEdge => "二流形邻接边",
            Self::NonManifoldEdge => "非流形边",
            Self::ConvexEdge => "凸边",
            Self::ConcaveEdge => "凹边",
            Self::SmoothEdge => "相切/光顺边",
            Self::UnknownDihedralEdge => "二面角未定边",
            Self::CoaxialFaces => "同轴面",
            Self::CoplanarFaces => "共面",
            Self::ParallelFaces => "平行面",
            Self::PerpendicularFaces => "垂直面",
            Self::ParallelAxes => "平行轴线",
            Self::PerpendicularAxes => "垂直相交轴线",
            Self::AxisParallelToPlane => "轴线平行于平面",
            Self::AxisNormalToPlane => "轴线垂直于平面",
            Self::FilletTransitionFace => "圆角过渡面候选",
            Self::ChamferTransitionFace => "倒角过渡面候选",
            Self::VerifiedFilletFace => "已验证圆角面组",
            Self::VerifiedChamferFace => "已验证倒角面组",
            Self::ContinuousFilletGroup => "连续圆角面组候选",
            Self::ContinuousChamferGroup => "连续倒角面组候选",
            Self::ParallelWallRecessCandidate => "平行双壁凹区候选",
            Self::TransitionJunctionCandidate => "三宿主过渡面交汇候选",
        }
    }

    pub const fn group(self) -> &'static str {
        match self {
            Self::Vertex => "顶点与连接",
            Self::Shell | Self::Solid | Self::Region | Self::Body | Self::Compound => "拓扑结构",
            Self::PlaneFace | Self::CylinderFace | Self::ConeFace | Self::SphereFace
            | Self::TorusFace | Self::BSplineFace | Self::OtherSurfaceFace => "曲面类型",
            Self::LineEdge | Self::CircleEdge | Self::EllipseEdge | Self::BSplineEdge
            | Self::OtherCurveEdge => "曲线类型",
            Self::OuterLoop | Self::InnerLoop | Self::OpenLoop
            | Self::ClosedWire | Self::OpenWire => "边界与轮廓",
            Self::BoundaryEdge | Self::SeamEdge | Self::ManifoldEdge | Self::NonManifoldEdge
            | Self::ConvexEdge | Self::ConcaveEdge | Self::SmoothEdge
            | Self::UnknownDihedralEdge => "面邻接与二面角",
            Self::CoaxialFaces | Self::CoplanarFaces | Self::ParallelFaces
            | Self::PerpendicularFaces | Self::ParallelAxes | Self::PerpendicularAxes
            | Self::AxisParallelToPlane | Self::AxisNormalToPlane => "几何关系",
            Self::FilletTransitionFace | Self::ChamferTransitionFace
            | Self::VerifiedFilletFace | Self::VerifiedChamferFace
            | Self::ContinuousFilletGroup | Self::ContinuousChamferGroup | Self::TransitionJunctionCandidate => "过渡特征",
            Self::ParallelWallRecessCandidate => "AAG 加工候选",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TopoGeomFeature {
    pub kind: TopoGeomFeatureKind,
    /// Primary source entity. For a relation this is the first face.
    pub entity_id: TopologyId,
    pub entity_kind: &'static str,
    /// Other source entities involved in this relation/transition.
    pub related_entity_ids: Vec<TopologyId>,
    /// Human-readable, unit-neutral geometry/topology facts for inspection.
    pub detail: String,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct AxisLine {
    origin: [f64; 3],
    direction: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Plane {
    origin: [f64; 3],
    normal: [f64; 3],
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn length(v: [f64; 3]) -> f64 { dot(v, v).sqrt() }
fn normalized(v: [f64; 3]) -> Option<[f64; 3]> {
    let len = length(v);
    (len.is_finite() && len > 1.0e-14).then(|| [v[0] / len, v[1] / len, v[2] / len])
}
fn parallel(a: [f64; 3], b: [f64; 3], angular_tolerance: f64) -> bool {
    normalized(a).zip(normalized(b)).is_some_and(|(a, b)| cross(a, b).iter().map(|v| v*v).sum::<f64>().sqrt() <= angular_tolerance)
}
fn point3(point: Point3) -> [f64; 3] { point.0 }

fn surface_axis(surface: &SurfaceGeometry) -> Option<AxisLine> {
    match surface {
        SurfaceGeometry::Cylinder { origin, axis, .. }
        | SurfaceGeometry::Cone { origin, axis, .. }
        | SurfaceGeometry::Torus { center: origin, axis, .. } => Some(AxisLine {
            origin: point3(*origin),
            direction: normalized(axis.0)?,
        }),
        _ => None,
    }
}
fn surface_plane(surface: &SurfaceGeometry) -> Option<Plane> {
    match surface {
        SurfaceGeometry::Plane { origin, normal } => Some(Plane {
            origin: point3(*origin),
            normal: normalized(normal.0)?,
        }),
        _ => None,
    }
}
fn axis_offset(a: AxisLine, b: AxisLine) -> f64 {
    length(cross(sub(b.origin, a.origin), a.direction))
}

fn axis_line_distance(a: AxisLine, b: AxisLine) -> Option<f64> {
    let cross_direction = cross(a.direction, b.direction);
    let denominator = length(cross_direction);
    if !denominator.is_finite() || denominator <= 1.0e-12 {
        return Some(axis_offset(a, b));
    }
    Some(dot(sub(b.origin, a.origin), cross_direction).abs() / denominator)
}

fn classify_face_relation(
    id_a: TopologyId,
    id_b: TopologyId,
    a: &cad_ir::topology::BRepFace,
    b: &cad_ir::topology::BRepFace,
    global_relation_scan: bool,
) -> Option<TopoGeomFeature> {
    let linear_tol = a.tolerance.max(b.tolerance).max(1.0e-8);
    let angular_tol = 1.0e-6;
    let mut relation = None;
    let mut detail = String::new();

    if let (Some(axis_a), Some(axis_b)) = (surface_axis(&a.surface), surface_axis(&b.surface)) {
        let alignment = dot(axis_a.direction, axis_b.direction).abs();
        if parallel(axis_a.direction, axis_b.direction, angular_tol) {
            let distance = axis_offset(axis_a, axis_b);
            if distance <= linear_tol {
                relation = Some(TopoGeomFeatureKind::CoaxialFaces);
                detail = format!(
                    "Face {} 与 Face {} 的解析轴线重合；线距 {:.3e} ≤ {:.3e}",
                    id_a.0, id_b.0, distance, linear_tol,
                );
            } else {
                relation = Some(TopoGeomFeatureKind::ParallelAxes);
                detail = format!("两解析曲面轴线平行但不重合；线距 {:.6}", distance);
            }
        } else if alignment <= angular_tol {
            let distance = axis_line_distance(axis_a, axis_b)?;
            if distance <= linear_tol {
                relation = Some(TopoGeomFeatureKind::PerpendicularAxes);
                detail = format!(
                    "两解析曲面轴线近似垂直且相交；最短距离 {:.3e} ≤ {:.3e}",
                    distance, linear_tol,
                );
            }
        }
    }

    if relation.is_none() {
        if let (Some(plane_a), Some(plane_b)) = (surface_plane(&a.surface), surface_plane(&b.surface)) {
            if parallel(plane_a.normal, plane_b.normal, angular_tol) {
                let distance = dot(sub(plane_b.origin, plane_a.origin), plane_a.normal).abs();
                if distance <= linear_tol {
                    relation = Some(TopoGeomFeatureKind::CoplanarFaces);
                    detail = format!("两平面法向平行且间距 {:.3e} ≤ {:.3e}", distance, linear_tol);
                } else {
                    relation = Some(TopoGeomFeatureKind::ParallelFaces);
                    detail = format!("两平面法向平行；间距 {:.6}", distance);
                }
            } else if dot(plane_a.normal, plane_b.normal).abs() <= angular_tol {
                relation = Some(TopoGeomFeatureKind::PerpendicularFaces);
                detail = "两平面法向近似正交".into();
            }
        } else if let (Some(plane), Some(axis)) = (
            surface_plane(&a.surface).or_else(|| surface_plane(&b.surface)),
            surface_axis(&a.surface).or_else(|| surface_axis(&b.surface)),
        ) {
            let alignment = dot(plane.normal, axis.direction).abs();
            if alignment <= angular_tol {
                relation = Some(TopoGeomFeatureKind::AxisParallelToPlane);
                detail = "解析曲面轴线平行于平面".into();
            } else if (alignment - 1.0).abs() <= angular_tol {
                relation = Some(TopoGeomFeatureKind::AxisNormalToPlane);
                detail = "解析曲面轴线垂直于平面".into();
            }
        }
    }

    let kind = relation?;
    let scope = if global_relation_scan {
        "全局解析曲面关系"
    } else {
        "大模型性能保护：仅检查共享边邻接面"
    };
    Some(TopoGeomFeature {
        kind,
        entity_id: id_a,
        entity_kind: "Face",
        related_entity_ids: vec![id_b],
        detail: format!("{}；{}", scope, detail),
    })
}

fn face_surface_kind(surface: &SurfaceGeometry) -> TopoGeomFeatureKind {
    match surface {
        SurfaceGeometry::Plane { .. } => TopoGeomFeatureKind::PlaneFace,
        SurfaceGeometry::Cylinder { .. } => TopoGeomFeatureKind::CylinderFace,
        SurfaceGeometry::Cone { .. } => TopoGeomFeatureKind::ConeFace,
        SurfaceGeometry::Sphere { .. } => TopoGeomFeatureKind::SphereFace,
        SurfaceGeometry::Torus { .. } => TopoGeomFeatureKind::TorusFace,
        SurfaceGeometry::BSpline(_) => TopoGeomFeatureKind::BSplineFace,
        SurfaceGeometry::Other { .. } => TopoGeomFeatureKind::OtherSurfaceFace,
    }
}
fn curve_kind(curve: &CurveGeometry) -> TopoGeomFeatureKind {
    match curve {
        CurveGeometry::Line { .. } => TopoGeomFeatureKind::LineEdge,
        CurveGeometry::Circle { .. } => TopoGeomFeatureKind::CircleEdge,
        CurveGeometry::Ellipse { .. } => TopoGeomFeatureKind::EllipseEdge,
        CurveGeometry::BSpline(_) => TopoGeomFeatureKind::BSplineEdge,
        CurveGeometry::Other { .. } => TopoGeomFeatureKind::OtherCurveEdge,
    }
}


/// Promote Quiddity's accepted manufacturing-edge records into source-linked
/// transition faces. Heuristic torus/plane detections remain explicitly marked
/// as candidates; only accepted records receive these verified kinds.
pub fn append_verified_transitions(
    features: &mut Vec<TopoGeomFeature>,
    recognized: &[crate::machining::legacy_quiddity::RecognizedFeature],
) {
    for feature in recognized {
        let kind = match feature.family.as_str() {
            "fillets" | "blends" => TopoGeomFeatureKind::VerifiedFilletFace,
            "chamfers" | "oriented_chamfers" | "internal_bevels" => TopoGeomFeatureKind::VerifiedChamferFace,
            _ => continue,
        };
        let mut face_ids = feature.defining_faces.iter()
            .chain(feature.constituent_faces.iter()).copied()
            .collect::<BTreeSet<_>>();
        if face_ids.is_empty() { continue; }
        let face_count = face_ids.len();
        let Some(entity_id) = face_ids.iter().next().copied() else { continue };
        face_ids.remove(&entity_id);
        features.push(TopoGeomFeature {
            kind,
            entity_id,
            entity_kind: "Face",
            related_entity_ids: face_ids.into_iter().collect(),
            detail: format!(
                "Quiddity 已接受加工特征 family={}；映射 {} 个 CAD-IR Face、{} 条边界链、{} 条边界 Edge。{}",
                feature.family,
                face_count,
                feature.boundary_chains.len(),
                feature.boundary_edges.len(),
                feature.boundary_chains.iter()
                    .map(|chain| format!("{}({} Edge)", chain.continuity.label(), chain.edge_ids.len()))
                    .collect::<Vec<_>>().join("；"),
            ),
        });
    }
    features.sort_by_key(|feature| (feature.kind, feature.entity_id, feature.related_entity_ids.clone()));
}

/// Checked entry point used by the application. Invalid IDs or broken topology references
/// must not be turned into apparently authoritative adjacency/relationship results.
pub fn recognize_topology_features_checked(
    brep: &BRepTopology,
    edge_adjacencies: &BTreeMap<TopologyId, crate::topology::EdgeAdjacencyKind>,
) -> Result<Vec<TopoGeomFeature>, String> {
    let mut graph=BrepAag::build(brep)?;
    graph.set_dihedrals(edge_adjacencies,crate::topology::brep_aag::DihedralSource::Unclassified);
    Ok(recognize_with_aag(brep,&graph))
}

/// Compatibility entry point that preserves validation errors. Invalid B-reps must never
/// look like a valid model with zero recognised topology features.
pub fn recognize_topology_features(
    brep: &BRepTopology,
    edge_adjacencies: &BTreeMap<TopologyId, crate::topology::EdgeAdjacencyKind>,
) -> Result<Vec<TopoGeomFeature>, String> {
    recognize_topology_features_checked(brep, edge_adjacencies)
}

fn recognize_topology_features_unchecked(
    brep: &BRepTopology,
    edge_adjacencies: &BTreeMap<TopologyId, crate::topology::EdgeAdjacencyKind>,
) -> Vec<TopoGeomFeature> {
    let Ok(mut graph)=BrepAag::index(brep)else{return Vec::new();};
    graph.set_dihedrals(edge_adjacencies,crate::topology::brep_aag::DihedralSource::Unclassified);
    recognize_with_aag(brep,&graph)
}

pub fn recognize_with_aag(brep:&BRepTopology,graph:&BrepAag)->Vec<TopoGeomFeature>{
    let mut features = Vec::new();
    let faces: HashMap<_, _> = brep.faces.iter().map(|face| (face.id, face)).collect();
    let edge_adjacencies=graph.dihedrals();
    // The graph's face domain is authoritative: partial AAG analysis must
    // never emit topology features for faces excluded by strict validation.
    let valid_face_ids:BTreeSet<_>=graph.components().keys().copied().collect();
    let partial_topology=valid_face_ids.len()!=brep.faces.len();

    // Structural entities are first-class topology, not machining features.
    // Their related IDs are Face IDs so the UI can highlight the exact underlying geometry.
    let shells_by_id: HashMap<_, _> = brep.shells.iter().map(|shell| (shell.id, shell)).collect();
    let regions_by_id: HashMap<_, _> = brep.regions.iter().map(|region| (region.id, region)).collect();
    let solids_by_id: HashMap<_, _> = brep.solids.iter().map(|solid| (solid.id, solid)).collect();
    let mut vertex_edges = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
    let mut vertex_faces = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
    for edge in &brep.edges {
        let incident_faces = graph.edge_faces(edge.id).to_vec();
        if incident_faces.is_empty(){continue;}
        for vertex in &edge.vertices {
            vertex_edges.entry(*vertex).or_default().insert(edge.id);
            vertex_faces.entry(*vertex).or_default().extend(incident_faces.iter().copied());
        }
    }
    for vertex in &brep.vertices {
        let related: Vec<TopologyId> = vertex_faces.get(&vertex.id).map(|faces| faces.iter().copied().collect())
            .unwrap_or_default();
        if related.is_empty(){continue;}
        features.push(TopoGeomFeature {
            kind: TopoGeomFeatureKind::Vertex,
            entity_id: vertex.id,
            entity_kind: "Vertex",
            related_entity_ids: related,
            detail: format!(
                "位置=({:.6}, {:.6}, {:.6})；容差={:.3e}；关联 Edge={}",
                vertex.point.0[0], vertex.point.0[1], vertex.point.0[2],
                vertex.tolerance,
                vertex_edges.get(&vertex.id).map_or(0, |edges| edges.len()),
            ),
        });
    }
    for shell in &brep.shells {
        let mut related:Vec<_> = shell.faces.iter().copied().filter(|id|valid_face_ids.contains(id)).collect();
        if related.is_empty(){continue;}
        related.sort_unstable();
        related.dedup();
        features.push(TopoGeomFeature {
            kind: TopoGeomFeatureKind::Shell,
            entity_id: shell.id,
            entity_kind: "Shell",
            detail: if related.len()==shell.faces.len(){
                format!("Face 数={}；闭合声明={}",related.len(),shell.is_closed)
            }else{
                format!("有效 Face 数={} / 源 Face 数={}；闭合性未验证（存在被隔离的无效 Face）",related.len(),shell.faces.len())
            },
            related_entity_ids: related,
        });
    }
    for solid in &brep.solids {
        if partial_topology{continue;}
        let mut related = solid.shells.iter()
            .filter_map(|id| shells_by_id.get(id))
            .flat_map(|shell| shell.faces.iter().copied())
            .collect::<Vec<_>>();
        related.retain(|id|valid_face_ids.contains(id));
        if related.is_empty(){continue;}
        related.sort_unstable();
        related.dedup();
        features.push(TopoGeomFeature {
            kind: TopoGeomFeatureKind::Solid,
            entity_id: solid.id,
            entity_kind: "Solid",
            detail: format!("Shell 数={}；Face 数={}", solid.shells.len(), related.len()),
            related_entity_ids: related,
        });
    }
    for region in &brep.regions {
        if partial_topology{continue;}
        let mut related = shells_by_id.get(&region.outer_shell)
            .map(|shell| shell.faces.clone()).unwrap_or_default();
        for shell_id in &region.void_shells {
            if let Some(shell) = shells_by_id.get(shell_id) {
                related.extend(shell.faces.iter().copied());
            }
        }
        related.retain(|id|valid_face_ids.contains(id));
        if related.is_empty(){continue;}
        related.sort_unstable();
        related.dedup();
        features.push(TopoGeomFeature {
            kind: TopoGeomFeatureKind::Region,
            entity_id: region.id,
            entity_kind: "Region",
            detail: format!(
                "外壳={}；空腔壳数={}；关联 Face 数={}",
                region.outer_shell.0, region.void_shells.len(), related.len(),
            ),
            related_entity_ids: related,
        });
    }
    for body in &brep.bodies {
        if partial_topology{continue;}
        let mut related = Vec::new();
        for region_id in &body.regions {
            if let Some(region) = regions_by_id.get(region_id) {
                if let Some(shell) = shells_by_id.get(&region.outer_shell) {
                    related.extend(shell.faces.iter().copied());
                }
                for shell_id in &region.void_shells {
                    if let Some(shell) = shells_by_id.get(shell_id) {
                        related.extend(shell.faces.iter().copied());
                    }
                }
            }
        }
        for shell_id in &body.shells {
            if let Some(shell) = shells_by_id.get(shell_id) {
                related.extend(shell.faces.iter().copied());
            }
        }
        related.retain(|id|valid_face_ids.contains(id));
        if related.is_empty(){continue;}
        related.sort_unstable();
        related.dedup();
        features.push(TopoGeomFeature {
            kind: TopoGeomFeatureKind::Body,
            entity_id: body.id,
            entity_kind: "Body",
            detail: format!(
                "类型={:?}；Region 数={}；直接 Shell 数={}；关联 Face 数={}",
                body.kind, body.regions.len(), body.shells.len(), related.len(),
            ),
            related_entity_ids: related,
        });
    }
    for compound in &brep.compounds {
        if partial_topology{continue;}
        let mut related = compound.faces.clone();
        for shell_id in &compound.shells {
            if let Some(shell) = shells_by_id.get(shell_id) {
                related.extend(shell.faces.iter().copied());
            }
        }
        for solid_id in &compound.solids {
            if let Some(solid) = solids_by_id.get(solid_id) {
                for shell_id in &solid.shells {
                    if let Some(shell) = shells_by_id.get(shell_id) {
                        related.extend(shell.faces.iter().copied());
                    }
                }
            }
        }
        related.retain(|id|valid_face_ids.contains(id));
        if related.is_empty(){continue;}
        related.sort_unstable();
        related.dedup();
        features.push(TopoGeomFeature {
            kind: TopoGeomFeatureKind::Compound,
            entity_id: compound.id,
            entity_kind: "Compound",
            detail: format!(
                "Solid 数={}；Shell 数={}；直接 Face 数={}；汇总 Face 数={}",
                compound.solids.len(), compound.shells.len(), compound.faces.len(), related.len(),
            ),
            related_entity_ids: related,
        });
    }

    for face in &brep.faces {
        if !valid_face_ids.contains(&face.id){continue;}
        let kind = face_surface_kind(&face.surface);
        let detail = match &face.surface {
            SurfaceGeometry::Cylinder { radius, .. } => format!("半径 {:.6}；Wire {}；周期 U={} V={}", radius, face.wires.len(), face.u_periodic, face.v_periodic),
            SurfaceGeometry::Cone { semi_angle, .. } => format!("半锥角 {:.6} rad；Wire {}", semi_angle, face.wires.len()),
            SurfaceGeometry::Sphere { radius, .. } => format!("半径 {:.6}；Wire {}", radius, face.wires.len()),
            SurfaceGeometry::Torus { major_radius, minor_radius, .. } => format!("主半径 {:.6}；次半径 {:.6}", major_radius, minor_radius),
            SurfaceGeometry::BSpline(surface) => format!("次数 U={} V={}；周期 U={} V={}", surface.u_degree, surface.v_degree, surface.u_periodic, surface.v_periodic),
            _ => format!("Wire {}；周期 U={} V={}", face.wires.len(), face.u_periodic, face.v_periodic),
        };
        features.push(TopoGeomFeature {
            kind, entity_id: face.id, entity_kind: "Face",
            related_entity_ids: Vec::new(), detail,
        });
    }

    for edge in &brep.edges {
        if graph.edge_faces(edge.id).is_empty(){continue;}
        let kind = curve_kind(&edge.curve);
        let detail = match &edge.curve {
            CurveGeometry::Circle { radius, .. } => format!("半径 {:.6}；闭合={}；端点数={}", radius, edge.is_closed, edge.vertices.len()),
            CurveGeometry::Ellipse { major_radius, minor_radius, .. } => format!("长半轴 {:.6}；短半轴 {:.6}", major_radius, minor_radius),
            CurveGeometry::BSpline(curve) => format!("次数={}；控制点={}；周期={}", curve.degree, curve.control_points.len(), curve.periodic),
            _ => format!("闭合={}；端点数={}；参数区间 [{:.6}, {:.6}]", edge.is_closed, edge.vertices.len(), edge.range.start, edge.range.end),
        };
        features.push(TopoGeomFeature {
            kind, entity_id: edge.id, entity_kind: "Edge",
            related_entity_ids: Vec::new(), detail,
        });
    }

    for boundary_loop in &brep.loops {
        if !valid_face_ids.contains(&boundary_loop.face){continue;}
        let kind = if !boundary_loop.is_closed {
            TopoGeomFeatureKind::OpenLoop
        } else {
            match boundary_loop.role {
                cad_ir::topology::WireRole::Outer => TopoGeomFeatureKind::OuterLoop,
                cad_ir::topology::WireRole::Inner => TopoGeomFeatureKind::InnerLoop,
                cad_ir::topology::WireRole::Unknown => continue,
            }
        };
        features.push(TopoGeomFeature {
            kind, entity_id: boundary_loop.id, entity_kind: "Loop",
            related_entity_ids: vec![boundary_loop.face],
            detail: format!("所属 Face={}；Coedge 数={}；闭合={}", boundary_loop.face.0, boundary_loop.coedges.len(), boundary_loop.is_closed),
        });
    }

    let mut wire_faces = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
    for face in &brep.faces {
        if !valid_face_ids.contains(&face.id){continue;}
        for wire_id in &face.wires {
            wire_faces.entry(*wire_id).or_default().insert(face.id);
        }
    }
    for wire in &brep.wires {
        if !wire_faces.contains_key(&wire.id){continue;}
        let kind = if wire.is_closed { TopoGeomFeatureKind::ClosedWire } else { TopoGeomFeatureKind::OpenWire };
        let edge_count = if wire.edge_uses.is_empty() { wire.edges.len() } else { wire.edge_uses.len() };
        features.push(TopoGeomFeature {
            kind, entity_id: wire.id, entity_kind: "Wire",
            related_entity_ids: wire_faces.get(&wire.id)
                .map(|ids| ids.iter().copied().collect()).unwrap_or_default(),
            detail: format!("Edge 数={}；闭合={}", edge_count, wire.is_closed),
        });
    }

    for edge in &brep.edges {
        let incident = graph.edge_faces(edge.id).to_vec();
        let Some(attr)=graph.edges().get(&edge.id)else{continue;};
        match attr.topology {
            EdgeTopology::Seam=>features.push(TopoGeomFeature{
                kind:TopoGeomFeatureKind::SeamEdge,entity_id:edge.id,entity_kind:"Edge",related_entity_ids:incident,
                detail:"周期面重复使用同一边；不建立面间邻接".into(),
            }),
            EdgeTopology::Ambiguous=>features.push(TopoGeomFeature{
                kind:TopoGeomFeatureKind::UnknownDihedralEdge,entity_id:edge.id,entity_kind:"Edge",related_entity_ids:incident,
                detail:"边使用来源或实体归属存在歧义；不建立识别图连接".into(),
            }),
            EdgeTopology::Boundary => features.push(TopoGeomFeature {
                kind: TopoGeomFeatureKind::BoundaryEdge,
                entity_id: edge.id, entity_kind: "Edge",
                related_entity_ids: incident,
                detail: "仅关联一个 Face，是开放壳边界候选".into(),
            }),
            EdgeTopology::Manifold => {
                let (a, b) = (incident[0], incident[1]);
                features.push(TopoGeomFeature {
                    kind: TopoGeomFeatureKind::ManifoldEdge,
                    entity_id: edge.id, entity_kind: "Edge",
                    related_entity_ids: incident.clone(),
                    detail: format!("连接两个 Face：{}、{}", a.0, b.0),
                });
                let (kind, arc_evidence) = match edge_adjacencies.get(&edge.id).copied().unwrap_or(crate::topology::EdgeAdjacencyKind::Unknown) {
                    crate::topology::EdgeAdjacencyKind::Convex => (TopoGeomFeatureKind::ConvexEdge, "逐边证据判定为凸连接"),
                    crate::topology::EdgeAdjacencyKind::Concave => (TopoGeomFeatureKind::ConcaveEdge, "逐边证据判定为凹连接"),
                    crate::topology::EdgeAdjacencyKind::Smooth => (TopoGeomFeatureKind::SmoothEdge, "逐边证据判定为法向连续/光顺连接"),
                    crate::topology::EdgeAdjacencyKind::Unknown => (TopoGeomFeatureKind::UnknownDihedralEdge, "缺少可靠逐边证据；单位未知、曲面求值失败或多边共享面歧义均不会猜测"),
                };
                features.push(TopoGeomFeature {
                    kind, entity_id: edge.id, entity_kind: "Edge",
                    related_entity_ids: incident,
                    detail: format!("共享边两侧 Face={}、{}；{}", a.0, b.0, arc_evidence),
                });
            }
            EdgeTopology::NonManifold => features.push(TopoGeomFeature {
                kind: TopoGeomFeatureKind::NonManifoldEdge,
                entity_id: edge.id, entity_kind: "Edge",
                related_entity_ids: incident.clone(),
                detail: format!("关联 {} 个 Face；边使用不满足二流形条件", incident.len()),
            }),
            _ => {}
        }
    }

    // Pairwise analytic surface relations. All tests are invariant under a
    // uniform change of length unit; positional tolerance is taken from the
    // two source faces and a scale-relative numerical floor.
    // Build connected-face components so coincident axes in two unrelated
    // solids are not reported as a relationship inside one part.
    let face_components=graph.components();

    // Search all analytic face pairs for modest B-reps so coaxial hole walls
    // and parallel datum faces are found even when they do not share an edge.
    // For very large models, keep the background pass bounded and use the
    // adjacency graph as the candidate set rather than an unbounded O(F^2) scan.
    let global_relation_scan = brep.faces.len() <= 2048;
    if global_relation_scan {
        // Stream the modest-model pair scan. Do not materialise O(F²) pairs in memory.
        for i in 0..brep.faces.len() {
            for j in (i + 1)..brep.faces.len() {
                let first_id = brep.faces[i].id;
                let second_id = brep.faces[j].id;
                let (Some(component_a),Some(component_b))=(face_components.get(&first_id),face_components.get(&second_id))else{continue;};
                if component_a != component_b { continue; }
                let (id_a, id_b) = if first_id <= second_id {
                    (first_id, second_id)
                } else {
                    (second_id, first_id)
                };
                let (Some(a), Some(b)) = (faces.get(&id_a), faces.get(&id_b)) else { continue };
                if let Some(feature) = classify_face_relation(id_a, id_b, a, b, true) {
                    features.push(feature);
                }
            }
        }
    } else {
        // For very large B-reps, keep the scan bounded to the adjacency graph.
        for (face_a, neighbours) in graph.neighbours() {
            for face_b in neighbours.keys() {
                if face_a >= face_b { continue; }
                let (Some(a), Some(b)) = (faces.get(face_a), faces.get(face_b)) else { continue };
                if let Some(feature) = classify_face_relation(*face_a, *face_b, a, b, false) {
                    features.push(feature);
                }
            }
        }
    }

    // Index each shared boundary once. A face-pair aggregate must not hide
    // conflicting dihedrals on different edges of the same two faces.
    let transition_boundaries=graph.neighbours();
    let ambiguous_transition_faces:BTreeSet<_>=graph.edges().values()
        .filter(|e|matches!(e.topology,EdgeTopology::NonManifold|EdgeTopology::Ambiguous)).flat_map(|e|e.faces.iter().copied()).collect();

    // Keep analytic evidence separate from accepted manufacturing intent.
    let transition_edges:HashMap<_,_>=brep.edges.iter().map(|e|(e.id,e)).collect();
    let transition_vertices:HashMap<_,_>=brep.vertices.iter().map(|v|(v.id,v)).collect();
    let mut straight_transitions=Vec::new();
    for face in &brep.faces {
        if !valid_face_ids.contains(&face.id)||ambiguous_transition_faces.contains(&face.id)||!face.tolerance.is_finite()||face.tolerance<0.0{continue;}
        let Some(boundaries)=transition_boundaries.get(&face.id) else{continue;};
        let smooth: BTreeMap<_,_>=boundaries.iter()
            .filter(|(_,edges)|!edges.is_empty()&&edges.iter().all(|e|edge_adjacencies.get(e)==Some(&crate::topology::EdgeAdjacencyKind::Smooth)))
            .map(|(&id,edges)|(id,edges.clone())).collect();
        match &face.surface {
            SurfaceGeometry::Torus{major_radius,minor_radius,..}=>{
                if !major_radius.is_finite()||!minor_radius.is_finite()||*minor_radius<=0.0||*major_radius<=*minor_radius||
                    !two_smooth_hosts(boundaries,edge_adjacencies){continue;}
                let mut hosts=smooth.iter();
                let Some((&a,ea))=hosts.next()else{continue;};
                let Some((&b,eb))=hosts.next()else{continue;};
                let (Some(ha),Some(hb))=(faces.get(&a),faces.get(&b))else{continue;};
                if let (Some(ra),Some(rb))=(toroidal_rim(face,ha,ea,&transition_edges,&transition_vertices),
                    toroidal_rim(face,hb,eb,&transition_edges,&transition_vertices)){
                    let tol=face.tolerance.max(ha.tolerance).max(hb.tolerance).max(1.0e-8)*4.0;
                    if length(sub(ra.center,rb.center))<=tol&&(ra.radius-rb.radius).abs()<=tol{continue;}
                    features.push(TopoGeomFeature{kind:TopoGeomFeatureKind::FilletTransitionFace,entity_id:face.id,
                        entity_kind:"Face",related_entity_ids:vec![a,b],
                        detail:format!("圆环过渡 R={:.6}；两条闭合圆边链、恒定解析半径及两侧相切载体已复核；用途未定",minor_radius)});
                }
            }
            SurfaceGeometry::Cylinder{origin,axis,radius}=>{
                // G1 joins to another cylinder are potential segment seams,
                // not additional planar supports. Their end geometry is checked
                // below and independently again during group assembly.
                let planar_smooth:BTreeMap<_,_>=smooth.iter().filter(|(id,_)|
                    faces.get(*id).is_some_and(|f|matches!(&f.surface,SurfaceGeometry::Plane{..})))
                    .map(|(&id,ids)|(id,ids.clone())).collect();
                if !radius.is_finite()||*radius<=0.0||!two_smooth_hosts(&planar_smooth,edge_adjacencies){continue;}
                let mut it=planar_smooth.iter();
                let Some((&a,ea))=it.next()else{continue;};
                let Some((&b,eb))=it.next()else{continue;};
                let (Some(ha),Some(hb))=(faces.get(&a),faces.get(&b))else{continue;};
                let (Some(pa),Some(pb))=(surface_plane(&ha.surface),surface_plane(&hb.surface))else{continue;};
                let Some(d)=normalized(axis.0)else{continue;};
                if [ha.tolerance,hb.tolerance].iter().any(|t|!t.is_finite()||*t<0.0){continue;}
                let tol=face.tolerance.max(ha.tolerance).max(hb.tolerance).max(1.0e-8)*4.0;
                if !tol.is_finite()||tol>=*radius*0.02||parallel(pa.normal,pb.normal,1.0e-6)||
                    origin.0.iter().any(|v|!v.is_finite())||
                    [pa,pb].iter().any(|p|p.origin.iter().any(|v|!v.is_finite())||
                        dot(p.normal,d).abs()>1.0e-6||
                        (dot(sub(origin.0,p.origin),p.normal).abs()-*radius).abs()>tol){continue;}
                let (Some(la),Some(lb))=(straight_chain(ea,d,tol,&transition_edges,&transition_vertices),
                    straight_chain(eb,d,tol,&transition_edges,&transition_vertices))else{continue;};
                if !matched_spans(&la,&lb,tol)||!point_on_plane(la.origin,pa,tol)||!point_on_plane(lb.origin,pb,tol)||
                    !cylinder_line_matches(la.origin,origin.0,d,*radius,tol)||
                    !cylinder_line_matches(lb.origin,origin.0,d,*radius,tol)||
                    !terminal_boundaries(boundaries,&[a,b],d,la.span,tol,&transition_edges,&transition_vertices){continue;}
                straight_transitions.push(StraightTransition{face:face.id,hosts:[a,b],
                    direction:d,rails:[la,lb],tolerance:tol,
                    section:TransitionSection::Fillet{radius:*radius,axis_origin:origin.0}});
                features.push(TopoGeomFeature{kind:TopoGeomFeatureKind::FilletTransitionFace,entity_id:face.id,
                    entity_kind:"Face",related_entity_ids:vec![a,b],
                    detail:format!("圆柱圆角 R={:.6}；两条连续直线边链、双侧相切平面及轴向范围已复核；用途未定",radius)});
            }
            SurfaceGeometry::Plane{..}=>{
                let Some(chamfer)=surface_plane(&face.surface)else{continue;};
                let mut measured=Vec::new();
                let candidates:Vec<_>=boundaries.iter().filter_map(|(&id,edges)|
                    faces.get(&id).and_then(|host|surface_plane(&host.surface).map(|plane|(id,edges,*host,plane)))).collect();
                for i in 0..candidates.len(){
                    for j in i+1..candidates.len(){
                        let (a,ea,ha,pa)=candidates[i];let (b,eb,hb,pb)=candidates[j];
                        let pair=BTreeMap::from([(a,ea.to_vec()),(b,eb.to_vec())]);
                        if !two_consistent_sharp_hosts(&pair,edge_adjacencies){continue;}
                        let tol=face.tolerance.max(ha.tolerance).max(hb.tolerance).max(1.0e-8)*4.0;
                        let Some(d)=normalized(cross(pa.normal,pb.normal))else{continue;};
                        if !tol.is_finite()||parallel(pa.normal,pb.normal,1.0e-6)||
                            parallel(chamfer.normal,pa.normal,1.0e-6)||parallel(chamfer.normal,pb.normal,1.0e-6)||
                            dot(chamfer.normal,d).abs()>1.0e-6{continue;}
                        let (Some(la),Some(lb))=(straight_chain(ea,d,tol,&transition_edges,&transition_vertices),
                            straight_chain(eb,d,tol,&transition_edges,&transition_vertices))else{continue;};
                        if !matched_spans(&la,&lb,tol)||
                            !terminal_boundaries(boundaries,&[a,b],d,la.span,tol,&transition_edges,&transition_vertices){continue;}
                        let Some((width,da,db,aa,ab))=chamfer_section(chamfer,pa,pb,&la,&lb,d,tol)else{continue;};
                        let feature=TopoGeomFeature{kind:TopoGeomFeatureKind::ChamferTransitionFace,entity_id:face.id,
                            entity_kind:"Face",related_entity_ids:vec![a,b],
                            detail:format!("平面倒角候选：截面斜宽 {:.6}；两侧退距 {:.6}/{:.6}；锐角 {:.3}°/{:.3}°；连续边链和端截面已复核",
                                width,da,db,aa,ab)};
                        measured.push((feature,StraightTransition{face:face.id,hosts:[a,b],
                            direction:d,rails:[la,lb],tolerance:tol,
                            section:TransitionSection::Chamfer{width,setbacks:[da,db],angles:[aa,ab]}}));
                    }
                }
                // Multiple plausible host pairs are not a reliable chamfer.
                if measured.len()==1 {
                    if let Some((feature,piece))=measured.pop(){features.push(feature);straight_transitions.push(piece);}
                }
            }
            _=>{}
        }
    }

    features.extend(continuous_transition_groups(&straight_transitions,transition_boundaries,edge_adjacencies,&transition_edges,&transition_vertices));
    features.sort_by_key(|feature| (feature.kind, feature.entity_id, feature.related_entity_ids.clone()));
    features
}

type EdgeIndex<'a>=HashMap<TopologyId,&'a cad_ir::topology::BRepEdge>;
type VertexIndex<'a>=HashMap<TopologyId,&'a cad_ir::topology::BRepVertex>;

// A conservative first multi-face family: splits of a straight constant
// section. Corner blends with changing spine or support faces are not merged.
#[derive(Clone,Copy,Debug)]
enum TransitionSection {
    Fillet{radius:f64,axis_origin:[f64;3]},
    Chamfer{width:f64,setbacks:[f64;2],angles:[f64;2]},
}
#[derive(Clone,Copy)]
struct StraightTransition {
    face:TopologyId,
    hosts:[TopologyId;2],
    direction:[f64;3],
    rails:[StraightChain;2],
    tolerance:f64,
    section:TransitionSection,
}
impl StraightTransition {
    fn kind(&self)->TopoGeomFeatureKind{
        match self.section{
            TransitionSection::Fillet{..}=>TopoGeomFeatureKind::ContinuousFilletGroup,
            TransitionSection::Chamfer{..}=>TopoGeomFeatureKind::ContinuousChamferGroup,
        }
    }
    fn end_points(&self,end:usize)->[[f64;3];2]{
        self.rails.map(|rail|{
            let delta=rail.span[end]-dot(rail.origin,self.direction);
            std::array::from_fn(|i|rail.origin[i]+delta*self.direction[i])
        })
    }
}
fn same_transition_section(a:&StraightTransition,b:&StraightTransition,tol:f64)->bool{
    if a.hosts!=b.hosts||a.kind()!=b.kind()||!tol.is_finite()||tol<=0.0||
        !parallel(a.direction,b.direction,1.0e-6){return false;}
    if a.rails.iter().zip(b.rails.iter()).any(|(x,y)|length(cross(sub(x.origin,y.origin),a.direction))>tol){return false;}
    match (a.section,b.section){
        (TransitionSection::Fillet{radius:r,axis_origin:x},TransitionSection::Fillet{radius:s,axis_origin:y})=>
            r.is_finite()&&s.is_finite()&&tol<r.min(s)*0.02&&(r-s).abs()<=tol&&
            length(cross(sub(x,y),a.direction))<=tol,
        (TransitionSection::Chamfer{width:w,setbacks:x,angles:ax},TransitionSection::Chamfer{width:v,setbacks:y,angles:ay})=>
            w.is_finite()&&v.is_finite()&&tol<w.min(v)*0.02&&(w-v).abs()<=tol&&
            x.iter().zip(y.iter()).all(|(u,v)|(u-v).abs()<=tol)&&
            ax.iter().zip(ay.iter()).all(|(u,v)|(u-v).abs()<=1.0e-4),
        _=>false,
    }
}
fn transition_join(a:&StraightTransition,b:&StraightTransition,shared:&[TopologyId],
    adjacency:&BTreeMap<TopologyId,crate::topology::EdgeAdjacencyKind>,
    edges:&EdgeIndex<'_>,vertices:&VertexIndex<'_>)->Option<(usize,usize)>{
    use crate::topology::EdgeAdjacencyKind::Smooth;
    let tol=a.tolerance.max(b.tolerance);
    if !same_transition_section(a,b,tol)||shared.len()!=1||adjacency.get(&shared[0])!=Some(&Smooth){return None;}
    let edge=edges.get(&shared[0])?;
    if edge.is_closed||edge.vertices.len()!=2||edge.vertices[0]==edge.vertices[1]||
        !edge.tolerance.is_finite()||edge.tolerance<0.0||edge.tolerance>tol{return None;}
    let p=vertices.get(&edge.vertices[0])?.point.0;
    let q=vertices.get(&edge.vertices[1])?.point.0;
    if p.iter().chain(q.iter()).any(|v|!v.is_finite())||length(sub(p,q))<=tol*2.0{return None;}
    let mut matches=Vec::new();
    for i in 0..2{
        for j in 0..2{
            let ap=a.end_points(i);let bp=b.end_points(j);
            let outward=a.direction.map(|v|if i==0{-v}else{v});
            let other=b.direction.map(|v|if j==0{-v}else{v});
            if dot(outward,other)>-1.0+1.0e-8||ap.iter().zip(bp.iter()).any(|(x,y)|length(sub(*x,*y))>tol){continue;}
            let matches_edge=(length(sub(p,ap[0]))<=tol&&length(sub(q,ap[1]))<=tol)||
                (length(sub(p,ap[1]))<=tol&&length(sub(q,ap[0]))<=tol);
            if !matches_edge{continue;}
            let valid=match (a.section,&edge.curve){
                (TransitionSection::Fillet{radius,axis_origin},CurveGeometry::Circle{center,axis,radius:r, ..})=>{
                    let sweep=(edge.range.end-edge.range.start).abs();
                    let expected=(dot(sub(p,center.0),sub(q,center.0))/(radius*radius)).clamp(-1.0,1.0).acos();
                    r.is_finite()&&(*r-radius).abs()<=tol&&parallel(axis.0,a.direction,1.0e-6)&&
                        length(cross(sub(center.0,axis_origin),a.direction))<=tol&&
                        dot(sub(p,center.0),a.direction).abs()<=tol&&
                        dot(sub(q,center.0),a.direction).abs()<=tol&&
                        (length(sub(p,center.0))-radius).abs()<=tol&&(length(sub(q,center.0))-radius).abs()<=tol&&
                        sweep.is_finite()&&sweep>1.0e-8&&(sweep-expected).abs()<=1.0e-6
                }
                (TransitionSection::Chamfer{width,..},CurveGeometry::Line{origin,direction})=>
                    parallel(direction.0,sub(q,p),1.0e-6)&&
                    length(cross(sub(p,origin.0),normalized(direction.0).unwrap_or([0.0;3])))<=tol&&
                    (length(sub(p,q))-width).abs()<=tol,
                _=>false,
            };
            if valid{matches.push((i,j));}
        }
    }
    if matches.len()==1{Some(matches[0])}else{None}
}
fn continuous_transition_groups(pieces:&[StraightTransition],
    boundaries:&BTreeMap<TopologyId,BTreeMap<TopologyId,Vec<TopologyId>>>,
    adjacency:&BTreeMap<TopologyId,crate::topology::EdgeAdjacencyKind>,
    edges:&EdgeIndex<'_>,vertices:&VertexIndex<'_>)->Vec<TopoGeomFeature>{
    let by_id:HashMap<_,_>=pieces.iter().enumerate().map(|(i,p)|(p.face,i)).collect();
    if by_id.len()!=pieces.len(){return Vec::new();}
    let mut graph=vec![Vec::<(usize,usize,usize)>::new();pieces.len()];
    for (i,a) in pieces.iter().enumerate(){
        if let Some(neighbours)=boundaries.get(&a.face){
            for (id,shared) in neighbours{
                let Some(&j)=by_id.get(id)else{continue;};
                if j<=i{continue;}
                if let Some((e,f))=transition_join(a,&pieces[j],shared,adjacency,edges,vertices){
                    graph[i].push((j,e,f));graph[j].push((i,f,e));
                }
            }
        }
    }
    let mut visited=BTreeSet::new();
    let mut out=Vec::new();
    for i in 0..pieces.len(){
        if visited.contains(&i)||graph[i].is_empty(){continue;}
        let mut pending=vec![i];let mut group=Vec::new();
        while let Some(j)=pending.pop(){
            if visited.insert(j){group.push(j);pending.extend(graph[j].iter().map(|&(k,_,_)|k));}
        }
        // Reject branches, loops and duplicate use of the same terminal.
        if group.len()<2||group.iter().any(|&j|graph[j].len()>2||
            (graph[j].len()==2&&graph[j][0].1==graph[j][1].1))||
            group.iter().filter(|&&j|graph[j].len()==1).count()!=2{continue;}
        let tol=group.iter().map(|&j|pieces[j].tolerance).fold(0.0_f64,f64::max);
        let anchor=&pieces[i];
        // Global consistency prevents incremental tolerance drift.
        if group.iter().any(|&j|!same_transition_section(anchor,&pieces[j],tol)){continue;}
        // All spans must cover one contiguous interval, including pieces whose
        // native axes run backwards. Do not count overlapping lengths twice.
        let mut spans:Vec<_>=group.iter().map(|&j|{
            let p=&pieces[j];
            let a=dot(p.end_points(0)[0],anchor.direction);
            let b=dot(p.end_points(1)[0],anchor.direction);
            [a.min(b),a.max(b)]
        }).collect();
        if spans.iter().flatten().any(|v|!v.is_finite()){continue;}
        spans.sort_by(|a,b|a[0].total_cmp(&b[0]));
        if spans.windows(2).any(|w|(w[0][1]-w[1][0]).abs()>tol){continue;}
        let mut ids:Vec<_>=group.iter().map(|&j|pieces[j].face).collect();ids.sort_unstable();
        let span=spans.last().unwrap()[1]-spans[0][0];
        if !span.is_finite()||span<=0.0{continue;}
        let detail=match anchor.section{
            TransitionSection::Fillet{radius,..}=>format!("{} 个圆柱圆角面；恒定 R={:.6}，连续轴向长度 {:.6}；共同支撑面 {}、{}；G1 接缝及端截面复核",ids.len(),radius,span,anchor.hosts[0].0,anchor.hosts[1].0),
            TransitionSection::Chamfer{width,setbacks,angles}=>format!("{} 个平面倒角面；斜宽 {:.6}，退距 {:.6}/{:.6}，角度 {:.3}/{:.3}°，连续长度 {:.6}；G1 接缝及端截面复核",ids.len(),width,setbacks[0],setbacks[1],angles[0],angles[1],span),
        };
        let primary=ids.remove(0);
        out.push(TopoGeomFeature{kind:anchor.kind(),entity_id:primary,entity_kind:"Face",related_entity_ids:ids,detail});
    }
    out
}

fn chain_connected(ids:&[TopologyId],edges:&EdgeIndex<'_>,closed:bool)->bool{
    if ids.is_empty(){return false;}
    let mut unique=BTreeSet::new();
    let mut graph=BTreeMap::<TopologyId,Vec<TopologyId>>::new();
    for id in ids{
        if !unique.insert(*id){return false;}
        let Some(e)=edges.get(id)else{return false;};
        match e.vertices.as_slice(){
            [_] if e.is_closed&&ids.len()==1=>return closed&&graph.is_empty(),
            [a,b] if a==b&&e.is_closed&&ids.len()==1=>return closed&&graph.is_empty(),
            [a,b] if a!=b&&!e.is_closed=>{
                graph.entry(*a).or_default().push(*b);graph.entry(*b).or_default().push(*a);
            }
            _=>return false,
        }
    }
    let end_count=graph.values().filter(|v|v.len()==1).count();
    let expected_ends=if closed{0}else{2};
    if graph.values().any(|v|v.len()>2)||end_count!=expected_ends{return false;}
    let Some(&first)=graph.keys().next()else{return false;};
    let mut pending=vec![first];let mut seen=BTreeSet::new();
    while let Some(v)=pending.pop(){
        if seen.insert(v){pending.extend(graph[&v].iter().copied());}
    }
    seen.len()==graph.len()
}

#[derive(Clone,Copy)]
struct StraightChain{origin:[f64;3],span:[f64;2]}
fn point_on_plane(p:[f64;3],plane:Plane,tol:f64)->bool{
    p.iter().chain(plane.origin.iter()).all(|v|v.is_finite())&&dot(sub(p,plane.origin),plane.normal).abs()<=tol
}
fn cylinder_line_matches(p:[f64;3],o:[f64;3],d:[f64;3],r:f64,tol:f64)->bool{
    (length(cross(sub(p,o),d))-r).abs()<=tol
}
fn straight_chain(ids:&[TopologyId],d:[f64;3],tol:f64,edges:&EdgeIndex<'_>,vertices:&VertexIndex<'_>)->Option<StraightChain>{
    if !tol.is_finite()||tol<=0.0||!chain_connected(ids,edges,false){return None;}
    let mut origin=None;let mut spans=Vec::new();
    for id in ids{
        let e=edges.get(id)?;
        let CurveGeometry::Line{origin:line,direction}=&e.curve else{return None;};
        if !e.tolerance.is_finite()||e.tolerance<0.0||e.tolerance>tol||!parallel(direction.0,d,1.0e-6)||
            line.0.iter().any(|v|!v.is_finite()){return None;}
        let p=vertices.get(&e.vertices[0])?.point.0;
        let q=vertices.get(&e.vertices[1])?.point.0;
        let reference=*origin.get_or_insert(p);
        if [p,q].iter().any(|v|v.iter().any(|x|!x.is_finite())||
            length(cross(sub(*v,reference),d))>tol||length(cross(sub(*v,line.0),d))>tol){return None;}
        let (a,b)=(dot(p,d),dot(q,d));
        if (a-b).abs()<=tol*2.0{return None;}
        spans.push([a.min(b),a.max(b)]);
    }
    spans.sort_by(|a,b|a[0].total_cmp(&b[0]));
    if spans.windows(2).any(|w|(w[0][1]-w[1][0]).abs()>tol){return None;}
    Some(StraightChain{origin:origin?,span:[spans.first()?[0],spans.last()?[1]]})
}
fn matched_spans(a:&StraightChain,b:&StraightChain,tol:f64)->bool{
    (a.span[0]-b.span[0]).abs()<=tol&&(a.span[1]-b.span[1]).abs()<=tol&&a.span[1]-a.span[0]>tol*100.0
}
fn terminal_boundaries(boundaries:&BTreeMap<TopologyId,Vec<TopologyId>>,hosts:&[TopologyId;2],
    d:[f64;3],span:[f64;2],tol:f64,edges:&EdgeIndex<'_>,vertices:&VertexIndex<'_>)->bool{
    // Other manifold neighbours may cap the transition at its two ends,
    // but may not interrupt the lengthwise host chains.
    for (&id,ids) in boundaries{
        if hosts.contains(&id){continue;}
        for edge_id in ids{
            let Some(edge)=edges.get(edge_id)else{return false;};
            if edge.vertices.is_empty(){return false;}
            let mut side=None;
            for v in &edge.vertices{
                let Some(vertex)=vertices.get(v)else{return false;};
                let z=dot(vertex.point.0,d);
                let end=if (z-span[0]).abs()<=tol{0}else if (z-span[1]).abs()<=tol{1}else{return false;};
                if side.is_some_and(|s|s!=end){return false;}
                side=Some(end);
            }
            // End edges must lie in the section plane, not just end there.
            match &edge.curve{
                CurveGeometry::Line{direction,..} if normalized(direction.0).is_some_and(|v|dot(v,d).abs()<=1.0e-6)=>{},
                CurveGeometry::Circle{axis,..} if parallel(axis.0,d,1.0e-6)=>{},
                _=>return false,
            }
        }
    }
    true
}
fn chamfer_section(chamfer:Plane,a:Plane,b:Plane,la:&StraightChain,lb:&StraightChain,
    d:[f64;3],tol:f64)->Option<(f64,f64,f64,f64,f64)>{
    if !point_on_plane(la.origin,a,tol)||!point_on_plane(lb.origin,b,tol)||
        !point_on_plane(la.origin,chamfer,tol)||!point_on_plane(lb.origin,chamfer,tol){return None;}
    let delta=sub(lb.origin,la.origin);
    let width=length(cross(delta,d));
    let da=dot(sub(la.origin,b.origin),b.normal).abs()/length(cross(a.normal,b.normal));
    let db=dot(sub(lb.origin,a.origin),a.normal).abs()/length(cross(a.normal,b.normal));
    let aa=dot(chamfer.normal,a.normal).abs().clamp(0.0,1.0).acos().to_degrees();
    let ab=dot(chamfer.normal,b.normal).abs().clamp(0.0,1.0).acos().to_degrees();
    if [width,da,db].iter().any(|x|!x.is_finite()||*x<=tol*100.0)||
        !aa.is_finite()||!ab.is_finite()||aa<=1.0e-4||ab<=1.0e-4{return None;}
    Some((width,da,db,aa,ab))
}

#[derive(Clone,Copy)]
struct CircleRim{center:[f64;3],radius:f64}
fn toroidal_rim(face:&cad_ir::topology::BRepFace,host:&cad_ir::topology::BRepFace,ids:&[TopologyId],
    edges:&EdgeIndex<'_>,vertices:&VertexIndex<'_>)->Option<CircleRim>{
    let SurfaceGeometry::Torus{center,axis,major_radius,minor_radius}=&face.surface else{return None;};
    let d=normalized(axis.0)?;
    let tol=face.tolerance.max(host.tolerance).max(1.0e-8)*4.0;
    if !tol.is_finite()||tol>=*minor_radius*0.02||center.0.iter().any(|v|!v.is_finite())||
        !chain_connected(ids,edges,true){return None;}
    let mut rim:Option<CircleRim>=None;let mut sweep=0.0;
    // Initial strict implementation accepts one full circle only. Summing
    // arc lengths and vertex connectivity cannot prove non-overlapping coverage
    // without a consistent per-curve parameter frame and oriented arc intervals.
    if ids.len()!=1{return None;}
    for id in ids{
        let e=edges.get(id)?;
        let CurveGeometry::Circle{center:ec,axis:ea,radius, ..}=&e.curve else{return None;};
        if !e.tolerance.is_finite()||e.tolerance<0.0||e.tolerance>tol||!radius.is_finite()||*radius<=tol*100.0||
            !parallel(ea.0,d,1.0e-6)||ec.0.iter().any(|v|!v.is_finite())||
            !e.range.start.is_finite()||!e.range.end.is_finite(){return None;}
        let r=*rim.get_or_insert(CircleRim{center:ec.0,radius:*radius});
        if length(sub(ec.0,r.center))>tol||(*radius-r.radius).abs()>tol{return None;}
        let angle=(e.range.end-e.range.start).abs();
        if !angle.is_finite()||angle<=1.0e-8||angle>std::f64::consts::TAU+1.0e-6{return None;}
        for id in &e.vertices{
            let p=vertices.get(id)?.point.0;
            let v=sub(p,ec.0);
            if p.iter().any(|x|!x.is_finite())||dot(v,d).abs()>tol||(length(v)-*radius).abs()>tol{return None;}
        }
        sweep+=angle;
    }
    if (sweep-std::f64::consts::TAU).abs()>1.0e-6{return None;}
    let r=rim?;let offset=sub(r.center,center.0);let z=dot(offset,d);
    if length(cross(offset,d))>tol||((r.radius-*major_radius).hypot(z)-*minor_radius).abs()>tol{return None;}
    match &host.surface{
        SurfaceGeometry::Plane{..}=>{
            let p=surface_plane(&host.surface)?;
            if !parallel(p.normal,d,1.0e-6)||!point_on_plane(r.center,p,tol)||
                (r.radius-*major_radius).abs()>tol||(z.abs()-*minor_radius).abs()>tol{return None;}
        }
        SurfaceGeometry::Cylinder{origin,axis,radius}=>{
            if !radius.is_finite()||(*radius-r.radius).abs()>tol||!parallel(axis.0,d,1.0e-6)||
                origin.0.iter().any(|v|!v.is_finite())||length(cross(sub(origin.0,r.center),d))>tol||
                z.abs()>tol||((r.radius-*major_radius).abs()-*minor_radius).abs()>tol{return None;}
        }
        _=>return None,
    }
    Some(r)
}

fn two_smooth_hosts(
    boundaries:&BTreeMap<TopologyId,Vec<TopologyId>>,
    adjacency:&BTreeMap<TopologyId,crate::topology::EdgeAdjacencyKind>,
)->bool {
    use crate::topology::EdgeAdjacencyKind::Smooth;
    boundaries.len()==2 && boundaries.values().all(|edges|
        !edges.is_empty() && edges.iter().all(|e|adjacency.get(e)==Some(&Smooth)))
}

fn two_consistent_sharp_hosts(
    boundaries:&BTreeMap<TopologyId,Vec<TopologyId>>,
    adjacency:&BTreeMap<TopologyId,crate::topology::EdgeAdjacencyKind>,
)->bool {
    use crate::topology::EdgeAdjacencyKind::{Convex,Concave};
    if boundaries.len()!=2||boundaries.values().any(Vec::is_empty){return false;}
    let mut consensus=None;
    for edge in boundaries.values().flatten(){
        let Some(&kind)=adjacency.get(edge) else{return false;};
        if !matches!(kind,Convex|Concave)||consensus.is_some_and(|previous|previous!=kind){return false;}
        consensus=Some(kind);
    }
    consensus.is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn empty_brep() -> BRepTopology {
        BRepTopology {
            vertices: vec![], edges: vec![], wires: vec![], loops: vec![], coedges: vec![],
            faces: vec![], shells: vec![], solids: vec![], regions: vec![], bodies: vec![], compounds: vec![],
        }
    }

    #[test]
    fn transition_candidates_require_all_shared_edges_to_agree() {
        use crate::topology::EdgeAdjacencyKind::{Smooth,Convex,Concave,Unknown};
        let boundaries=BTreeMap::from([(TopologyId(1),vec![TopologyId(10),TopologyId(11)]),
            (TopologyId(2),vec![TopologyId(12)])]);
        let mut evidence=BTreeMap::from([(TopologyId(10),Smooth),(TopologyId(11),Smooth),(TopologyId(12),Smooth)]);
        assert!(two_smooth_hosts(&boundaries,&evidence));
        evidence.insert(TopologyId(11),Unknown);
        assert!(!two_smooth_hosts(&boundaries,&evidence));
        evidence.insert(TopologyId(11),Convex);
        assert!(!two_smooth_hosts(&boundaries,&evidence));
        evidence.insert(TopologyId(10),Convex);
        evidence.insert(TopologyId(12),Convex);
        assert!(two_consistent_sharp_hosts(&boundaries,&evidence));
        evidence.insert(TopologyId(12),Concave);
        assert!(!two_consistent_sharp_hosts(&boundaries,&evidence));
        evidence.remove(&TopologyId(12));
        assert!(!two_consistent_sharp_hosts(&boundaries,&evidence));
    }

    #[test]
    fn straight_boundary_rejects_disconnected_branch_and_overlapping_segments(){
        use cad_ir::topology::{BRepEdge,BRepVertex,Direction3,Orientation,ParameterRange};
        let vertices:Vec<_>=[0.0,1.0,2.0,3.0].into_iter().enumerate().map(|(i,z)|BRepVertex{
            id:TopologyId(i as u64+1),point:Point3([0.0,0.0,z]),tolerance:1.0e-7
        }).collect();
        let edge=|id:u64,a:u64,b:u64|BRepEdge{
            id:TopologyId(id),vertices:vec![TopologyId(a),TopologyId(b)],
            curve:CurveGeometry::Line{origin:Point3([0.0,0.0,0.0]),direction:Direction3([0.0,0.0,1.0])},
            range:ParameterRange{start:0.0,end:1.0},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false,
        };
        let es=[edge(10,1,2),edge(11,2,3),edge(12,2,4),edge(13,3,4),edge(14,1,3)];
        let ei:EdgeIndex<'_>=es.iter().map(|e|(e.id,e)).collect();
        let vi:VertexIndex<'_>=vertices.iter().map(|v|(v.id,v)).collect();
        let check=|ids:&[TopologyId]|straight_chain(ids,[0.0,0.0,1.0],1.0e-6,&ei,&vi);
        assert_eq!(check(&[TopologyId(11),TopologyId(10)]).unwrap().span,[0.0,2.0]);
        assert!(check(&[TopologyId(10),TopologyId(13)]).is_none());
        assert!(check(&[TopologyId(10),TopologyId(11),TopologyId(12)]).is_none());
        assert!(check(&[TopologyId(14),TopologyId(11)]).is_none());
        assert!(check(&[TopologyId(10),TopologyId(10)]).is_none());
    }

    #[test]
    fn planar_chamfer_measures_unequal_setbacks_without_assuming_45_degrees(){
        let a=Plane{origin:[0.0;3],normal:[1.0,0.0,0.0]};
        let b=Plane{origin:[0.0;3],normal:[0.0,1.0,0.0]};
        let c=Plane{origin:[0.0,2.0,0.0],normal:normalized([2.0,3.0,0.0]).unwrap()};
        let la=StraightChain{origin:[0.0,2.0,0.0],span:[0.0,10.0]};
        let lb=StraightChain{origin:[3.0,0.0,0.0],span:[0.0,10.0]};
        let (w,da,db,aa,ab)=chamfer_section(c,a,b,&la,&lb,[0.0,0.0,1.0],1.0e-6).unwrap();
        assert!((w-13.0_f64.sqrt()).abs()<1.0e-9);
        assert!((da-2.0).abs()<1.0e-9&&(db-3.0).abs()<1.0e-9);
        assert!((aa+ab-90.0).abs()<1.0e-9);
        let mut shifted=lb;shifted.span=[1.0,11.0];
        assert!(!matched_spans(&la,&shifted,1.0e-6));
        shifted.origin[0]=4.0;
        assert!(chamfer_section(c,a,b,&la,&shifted,[0.0,0.0,1.0],1.0e-6).is_none());
    }

    #[test]
    fn toroidal_fillet_rim_requires_constant_radius_and_tangent_host(){
        use cad_ir::topology::{BRepEdge,BRepVertex,Direction3,Orientation,ParameterRange};
        let torus=analytic_face(1,SurfaceGeometry::Torus{center:Point3([0.0;3]),axis:Direction3([0.0,0.0,1.0]),
            major_radius:5.0,minor_radius:1.0});
        let plane=analytic_face(2,SurfaceGeometry::Plane{origin:Point3([0.0,0.0,1.0]),normal:Direction3([0.0,0.0,1.0])});
        let wrong=analytic_face(3,SurfaceGeometry::Plane{origin:Point3([0.0,0.0,0.8]),normal:Direction3([0.0,0.0,1.0])});
        let vertices=[BRepVertex{id:TopologyId(10),point:Point3([5.0,0.0,1.0]),tolerance:1.0e-7}];
        let mut e=BRepEdge{id:TopologyId(11),vertices:vec![TopologyId(10)],
            curve:CurveGeometry::Circle{center:Point3([0.0,0.0,1.0]),axis:Direction3([0.0,0.0,1.0]),radius:5.0, ref_dir: None},
            range:ParameterRange{start:0.0,end:std::f64::consts::TAU},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:true};
        let vi:VertexIndex<'_>=vertices.iter().map(|v|(v.id,v)).collect();
        {
            let ei=HashMap::from([(e.id,&e)]);
            assert!(toroidal_rim(&torus,&plane,&[e.id],&ei,&vi).is_some());
            assert!(toroidal_rim(&torus,&wrong,&[e.id],&ei,&vi).is_none());
        }
        e.range.end=std::f64::consts::PI;
        let ei=HashMap::from([(e.id,&e)]);
        assert!(toroidal_rim(&torus,&plane,&[e.id],&ei,&vi).is_none());
    }

    fn chamfer_piece(id:u64,start:f64,end:f64)->StraightTransition{
        StraightTransition{face:TopologyId(id),hosts:[TopologyId(100),TopologyId(101)],
            direction:[0.0,0.0,1.0],rails:[
                StraightChain{origin:[0.0,2.0,start],span:[start,end]},
                StraightChain{origin:[3.0,0.0,start],span:[start,end]}],
            tolerance:1.0e-6,section:TransitionSection::Chamfer{width:13.0_f64.sqrt(),
                setbacks:[2.0,3.0],angles:[33.6900675,56.3099325]}}
    }
    #[test]
    fn split_chamfers_require_real_smooth_end_join_and_same_section(){
        use cad_ir::topology::{BRepEdge,BRepVertex,Direction3,Orientation,ParameterRange};
        use crate::topology::EdgeAdjacencyKind::{Smooth,Convex};
        let a=chamfer_piece(1,0.0,5.0);
        let mut b=chamfer_piece(2,5.0,10.0);
        let vs=[BRepVertex{id:TopologyId(20),point:Point3([0.0,2.0,5.0]),tolerance:1.0e-7},
            BRepVertex{id:TopologyId(21),point:Point3([3.0,0.0,5.0]),tolerance:1.0e-7}];
        let e=BRepEdge{id:TopologyId(30),vertices:vec![TopologyId(20),TopologyId(21)],
            curve:CurveGeometry::Line{origin:vs[0].point,direction:Direction3(normalized([3.0,-2.0,0.0]).unwrap())},
            range:ParameterRange{start:0.0,end:13.0_f64.sqrt()},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false};
        let ei=HashMap::from([(e.id,&e)]);let vi:VertexIndex<'_>=vs.iter().map(|v|(v.id,v)).collect();
        let mut adjacency=BTreeMap::from([(e.id,Smooth)]);
        let bounds=BTreeMap::from([(a.face,BTreeMap::from([(b.face,vec![e.id])])),
            (b.face,BTreeMap::from([(a.face,vec![e.id])]))]);
        let group=|p:&[StraightTransition],adj:&BTreeMap<_,_>,bound:&BTreeMap<_,_>|
            continuous_transition_groups(p,bound,adj,&ei,&vi);
        let g=group(&[a,b],&adjacency,&bounds);
        assert_eq!(g.len(),1);assert_eq!(g[0].kind,TopoGeomFeatureKind::ContinuousChamferGroup);
        assert_eq!(g[0].entity_id,TopologyId(1));assert_eq!(g[0].related_entity_ids,vec![TopologyId(2)]);
        assert!(group(&[a,b],&adjacency,&BTreeMap::new()).is_empty());
        adjacency.insert(e.id,Convex);
        assert!(group(&[a,b],&adjacency,&bounds).is_empty());
        adjacency.insert(e.id,Smooth);
        b.rails[0].span=[-10.0,-5.0];b.rails[1].span=[-10.0,-5.0];b.direction=[0.0,0.0,-1.0];
        assert_eq!(group(&[a,b],&adjacency,&bounds).len(),1);
        b.hosts[1]=TopologyId(102);
        assert!(group(&[a,b],&adjacency,&bounds).is_empty());
        b.hosts=a.hosts;b.section=TransitionSection::Chamfer{width:4.0,setbacks:[2.0,3.0],angles:[33.6900675,56.3099325]};
        assert!(group(&[a,b],&adjacency,&bounds).is_empty());
    }

    #[test]
    fn split_cylindrical_fillet_requires_same_axis_radius_and_arc(){
        use cad_ir::topology::{BRepEdge,BRepVertex,Direction3,Orientation,ParameterRange};
        use crate::topology::EdgeAdjacencyKind::Smooth;
        let make=|id:u64,lo:f64,hi:f64|StraightTransition{face:TopologyId(id),
            hosts:[TopologyId(100),TopologyId(101)],direction:[0.0,0.0,1.0],
            rails:[StraightChain{origin:[2.0,0.0,lo],span:[lo,hi]},
                StraightChain{origin:[0.0,2.0,lo],span:[lo,hi]}],
            tolerance:1.0e-6,section:TransitionSection::Fillet{radius:2.0,axis_origin:[0.0;3]}};
        let a=make(1,0.0,5.0);let mut b=make(2,5.0,10.0);
        let vs=[BRepVertex{id:TopologyId(20),point:Point3([2.0,0.0,5.0]),tolerance:1.0e-7},
            BRepVertex{id:TopologyId(21),point:Point3([0.0,2.0,5.0]),tolerance:1.0e-7}];
        let mut e=BRepEdge{id:TopologyId(30),vertices:vec![TopologyId(20),TopologyId(21)],
            curve:CurveGeometry::Circle{center:Point3([0.0,0.0,5.0]),axis:Direction3([0.0,0.0,1.0]),radius:2.0, ref_dir: None},
            range:ParameterRange{start:0.0,end:std::f64::consts::FRAC_PI_2},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false};
        let vi:VertexIndex<'_>=vs.iter().map(|v|(v.id,v)).collect();let adjacency=BTreeMap::from([(e.id,Smooth)]);
        {
            let ei=HashMap::from([(e.id,&e)]);
            assert_eq!(transition_join(&a,&b,&[e.id],&adjacency,&ei,&vi),Some((1,0)));
            b.section=TransitionSection::Fillet{radius:2.1,axis_origin:[0.0;3]};
            assert!(transition_join(&a,&b,&[e.id],&adjacency,&ei,&vi).is_none());
            b.section=TransitionSection::Fillet{radius:2.0,axis_origin:[0.1,0.0,0.0]};
            assert!(transition_join(&a,&b,&[e.id],&adjacency,&ei,&vi).is_none());
        }
        b=make(2,5.0,10.0);e.range.end=3.0*std::f64::consts::FRAC_PI_2;
        let ei=HashMap::from([(e.id,&e)]);
        assert!(transition_join(&a,&b,&[e.id],&adjacency,&ei,&vi).is_none());
    }

    #[test]
    fn empty_brep_has_no_topology_features() {
        let brep = empty_brep();
        assert!(recognize_topology_features(&brep, &BTreeMap::new()).unwrap().is_empty());
    }

    #[test]
    fn topology_inventory_includes_vertices_and_body_hierarchy() {
        use cad_ir::topology::{
            BRepBody, BRepBodyKind, BRepCompound, BRepRegion, BRepShell, BRepSolid, BRepVertex,
        };
        let mut brep = empty_brep();
        brep.vertices.push(BRepVertex {
            id: TopologyId(1),
            point: Point3([1.0, 2.0, 3.0]),
            tolerance: 1.0e-7,
        });
        brep.shells.push(BRepShell {
            id: TopologyId(2), faces: Vec::new(), is_closed: false,
        });
        brep.solids.push(BRepSolid {
            id: TopologyId(3), shells: vec![TopologyId(2)],
        });
        brep.regions.push(BRepRegion {
            id: TopologyId(4), outer_shell: TopologyId(2), void_shells: Vec::new(),
        });
        brep.bodies.push(BRepBody {
            id: TopologyId(5), kind: BRepBodyKind::Sheet,
            regions: vec![TopologyId(4)], shells: vec![TopologyId(2)],
        });
        brep.compounds.push(BRepCompound {
            id: TopologyId(6), solids: vec![TopologyId(3)],
            shells: vec![TopologyId(2)], faces: Vec::new(),
        });
        let features = recognize_topology_features_unchecked(&brep, &BTreeMap::new());
        for kind in [
            TopoGeomFeatureKind::Vertex, TopoGeomFeatureKind::Shell,
            TopoGeomFeatureKind::Solid, TopoGeomFeatureKind::Region,
            TopoGeomFeatureKind::Body, TopoGeomFeatureKind::Compound,
        ] {
            assert!(features.iter().any(|feature| feature.kind == kind));
        }
    }

    #[test]
    fn checked_topology_recognition_rejects_duplicate_entity_ids() {
        use cad_ir::topology::{BRepEdge, BRepVertex, CurveGeometry, Direction3, ParameterRange};
        let mut brep = empty_brep();
        let vertex_a = TopologyId(1);
        let vertex_b = TopologyId(2);
        brep.vertices = vec![
            BRepVertex { id: vertex_a, point: Point3([0.0, 0.0, 0.0]), tolerance: 1.0e-7 },
            BRepVertex { id: vertex_b, point: Point3([1.0, 0.0, 0.0]), tolerance: 1.0e-7 },
        ];
        brep.edges = vec![
            BRepEdge {
                id: TopologyId(3), vertices: vec![vertex_a, vertex_b],
                curve: CurveGeometry::Line { origin: Point3([0.0, 0.0, 0.0]), direction: Direction3([1.0, 0.0, 0.0]) },
                range: cad_ir::topology::ParameterRange { start: 0.0, end: 1.0 },
                orientation: cad_ir::topology::Orientation::Forward, tolerance: 1.0e-7, is_closed: false,
            },
            BRepEdge {
                id: TopologyId(3), vertices: vec![vertex_a, vertex_b],
                curve: CurveGeometry::Line { origin: Point3([0.0, 0.0, 0.0]), direction: Direction3([1.0, 0.0, 0.0]) },
                range: ParameterRange { start: 0.0, end: 1.0 },
                orientation: cad_ir::topology::Orientation::Forward, tolerance: 1.0e-7, is_closed: false,
            },
        ];
        assert!(recognize_topology_features_checked(&brep, &BTreeMap::new()).is_err());
        assert!(recognize_topology_features(&brep, &BTreeMap::new()).is_err());
    }

    fn analytic_face(id: u64, surface: SurfaceGeometry) -> cad_ir::topology::BRepFace {
        cad_ir::topology::BRepFace {
            id: TopologyId(id),
            wires: Vec::new(),
            wire_roles: Vec::new(),
            edge_curves: Vec::new(),
            uv_bounds: None,
            u_periodic: false,
            v_periodic: false,
            surface,
            orientation: cad_ir::topology::Orientation::Forward,
            tolerance: 1.0e-7,
            material_index: None,
        }
    }

    #[test]
    fn analytic_axis_and_plane_relations_use_geometrically_correct_labels() {
        use cad_ir::topology::{Direction3, Point3};

        let z_axis = SurfaceGeometry::Cylinder {
            origin: Point3([0.0, 0.0, 0.0]),
            axis: Direction3([0.0, 0.0, 1.0]),
            radius: 5.0,
        };
        let parallel_axis = SurfaceGeometry::Cylinder {
            origin: Point3([10.0, 0.0, 0.0]),
            axis: Direction3([0.0, 0.0, 1.0]),
            radius: 2.0,
        };
        let perpendicular_axis = SurfaceGeometry::Cylinder {
            origin: Point3([0.0, 0.0, 0.0]),
            axis: Direction3([1.0, 0.0, 0.0]),
            radius: 2.0,
        };
        let parallel_relation = classify_face_relation(
            TopologyId(1), TopologyId(2),
            &analytic_face(1, z_axis.clone()),
            &analytic_face(2, parallel_axis),
            true,
        ).unwrap();
        assert_eq!(parallel_relation.kind, TopoGeomFeatureKind::ParallelAxes);

        let perpendicular_relation = classify_face_relation(
            TopologyId(1), TopologyId(3),
            &analytic_face(1, z_axis.clone()),
            &analytic_face(3, perpendicular_axis),
            true,
        ).unwrap();
        assert_eq!(perpendicular_relation.kind, TopoGeomFeatureKind::PerpendicularAxes);

        let plane_parallel_to_axis = SurfaceGeometry::Plane {
            origin: Point3([0.0, 0.0, 0.0]),
            normal: Direction3([1.0, 0.0, 0.0]),
        };
        let plane_normal_to_axis = SurfaceGeometry::Plane {
            origin: Point3([0.0, 0.0, 0.0]),
            normal: Direction3([0.0, 0.0, 1.0]),
        };
        let relation = classify_face_relation(
            TopologyId(1), TopologyId(4),
            &analytic_face(1, z_axis.clone()),
            &analytic_face(4, plane_parallel_to_axis),
            true,
        ).unwrap();
        assert_eq!(relation.kind, TopoGeomFeatureKind::AxisParallelToPlane);

        let relation = classify_face_relation(
            TopologyId(1), TopologyId(5),
            &analytic_face(1, z_axis),
            &analytic_face(5, plane_normal_to_axis),
            true,
        ).unwrap();
        assert_eq!(relation.kind, TopoGeomFeatureKind::AxisNormalToPlane);
    }

    #[test]
    fn analytic_parallel_helper_is_unit_independent() {
        assert!(parallel([0.0, 0.0, 2.0], [0.0, 0.0, -7.0], 1.0e-8));
        assert!(!parallel([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 1.0e-8));
    }
}
