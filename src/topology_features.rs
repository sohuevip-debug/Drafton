//! Exact B-rep topology/geometric feature extraction for drawing preparation.
//! This module consumes CAD-IR B-rep entities only. It never reads tessellation.

use std::collections::{BTreeMap, BTreeSet, HashMap};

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
            Self::BoundaryEdge | Self::ManifoldEdge | Self::NonManifoldEdge
            | Self::ConvexEdge | Self::ConcaveEdge | Self::SmoothEdge
            | Self::UnknownDihedralEdge => "面邻接与二面角",
            Self::CoaxialFaces | Self::CoplanarFaces | Self::ParallelFaces
            | Self::PerpendicularFaces | Self::ParallelAxes | Self::PerpendicularAxes
            | Self::AxisParallelToPlane | Self::AxisNormalToPlane => "几何关系",
            Self::FilletTransitionFace | Self::ChamferTransitionFace
            | Self::VerifiedFilletFace | Self::VerifiedChamferFace => "过渡特征",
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
    recognized: &[crate::feature_recognition::RecognizedFeature],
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
    edge_adjacencies: &BTreeMap<TopologyId, crate::feature_recognition::EdgeAdjacencyKind>,
) -> Result<Vec<TopoGeomFeature>, String> {
    if let Err(errors) = brep.validate() {
        let examples = errors.iter().take(8).map(|error| format!("{error:?}"))
            .collect::<Vec<_>>().join("；");
        return Err(format!(
            "CAD-IR B-Rep 拓扑校验失败：{} 项错误。{}{}",
            errors.len(),
            examples,
            if errors.len() > 8 { "；其余错误已省略" } else { "" },
        ));
    }
    Ok(recognize_topology_features_unchecked(brep, edge_adjacencies))
}

/// Compatibility entry point that preserves validation errors. Invalid B-reps must never
/// look like a valid model with zero recognised topology features.
pub fn recognize_topology_features(
    brep: &BRepTopology,
    edge_adjacencies: &BTreeMap<TopologyId, crate::feature_recognition::EdgeAdjacencyKind>,
) -> Result<Vec<TopoGeomFeature>, String> {
    recognize_topology_features_checked(brep, edge_adjacencies)
}

fn recognize_topology_features_unchecked(
    brep: &BRepTopology,
    edge_adjacencies: &BTreeMap<TopologyId, crate::feature_recognition::EdgeAdjacencyKind>,
) -> Vec<TopoGeomFeature> {
    let mut features = Vec::new();
    let faces: HashMap<_, _> = brep.faces.iter().map(|face| (face.id, face)).collect();
    let mut face_neighbours = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
    let edge_faces: BTreeMap<TopologyId, Vec<TopologyId>> = brep.edge_incidence()
        .into_iter().map(|incidence| (incidence.edge, incidence.faces)).collect();

    // Structural entities are first-class topology, not machining features.
    // Their related IDs are Face IDs so the UI can highlight the exact underlying geometry.
    let shells_by_id: HashMap<_, _> = brep.shells.iter().map(|shell| (shell.id, shell)).collect();
    let regions_by_id: HashMap<_, _> = brep.regions.iter().map(|region| (region.id, region)).collect();
    let solids_by_id: HashMap<_, _> = brep.solids.iter().map(|solid| (solid.id, solid)).collect();
    let mut vertex_edges = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
    let mut vertex_faces = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
    for edge in &brep.edges {
        let incident_faces = edge_faces.get(&edge.id).cloned().unwrap_or_default();
        for vertex in &edge.vertices {
            vertex_edges.entry(*vertex).or_default().insert(edge.id);
            vertex_faces.entry(*vertex).or_default().extend(incident_faces.iter().copied());
        }
    }
    for vertex in &brep.vertices {
        let related = vertex_faces.get(&vertex.id).map(|faces| faces.iter().copied().collect())
            .unwrap_or_default();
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
        let mut related = shell.faces.clone();
        related.sort_unstable();
        related.dedup();
        features.push(TopoGeomFeature {
            kind: TopoGeomFeatureKind::Shell,
            entity_id: shell.id,
            entity_kind: "Shell",
            detail: format!("Face 数={}；闭合={}", related.len(), shell.is_closed),
            related_entity_ids: related,
        });
    }
    for solid in &brep.solids {
        let mut related = solid.shells.iter()
            .filter_map(|id| shells_by_id.get(id))
            .flat_map(|shell| shell.faces.iter().copied())
            .collect::<Vec<_>>();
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
        let mut related = shells_by_id.get(&region.outer_shell)
            .map(|shell| shell.faces.clone()).unwrap_or_default();
        for shell_id in &region.void_shells {
            if let Some(shell) = shells_by_id.get(shell_id) {
                related.extend(shell.faces.iter().copied());
            }
        }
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
        for wire_id in &face.wires {
            wire_faces.entry(*wire_id).or_default().insert(face.id);
        }
    }
    for wire in &brep.wires {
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
        let incident = edge_faces.get(&edge.id).cloned().unwrap_or_default();
        match incident.len() {
            1 => features.push(TopoGeomFeature {
                kind: TopoGeomFeatureKind::BoundaryEdge,
                entity_id: edge.id, entity_kind: "Edge",
                related_entity_ids: incident,
                detail: "仅关联一个 Face，是开放壳边界候选".into(),
            }),
            2 => {
                let (a, b) = (incident[0], incident[1]);
                face_neighbours.entry(a).or_default().insert(b);
                face_neighbours.entry(b).or_default().insert(a);
                features.push(TopoGeomFeature {
                    kind: TopoGeomFeatureKind::ManifoldEdge,
                    entity_id: edge.id, entity_kind: "Edge",
                    related_entity_ids: incident.clone(),
                    detail: format!("连接两个 Face：{}、{}", a.0, b.0),
                });
                let (kind, arc_evidence) = match edge_adjacencies.get(&edge.id).copied().unwrap_or(crate::feature_recognition::EdgeAdjacencyKind::Unknown) {
                    crate::feature_recognition::EdgeAdjacencyKind::Convex => (TopoGeomFeatureKind::ConvexEdge, "逐边证据判定为凸连接"),
                    crate::feature_recognition::EdgeAdjacencyKind::Concave => (TopoGeomFeatureKind::ConcaveEdge, "逐边证据判定为凹连接"),
                    crate::feature_recognition::EdgeAdjacencyKind::Smooth => (TopoGeomFeatureKind::SmoothEdge, "逐边证据判定为法向连续/光顺连接"),
                    crate::feature_recognition::EdgeAdjacencyKind::Unknown => (TopoGeomFeatureKind::UnknownDihedralEdge, "缺少可靠逐边证据；单位未知、曲面求值失败或多边共享面歧义均不会猜测"),
                };
                features.push(TopoGeomFeature {
                    kind, entity_id: edge.id, entity_kind: "Edge",
                    related_entity_ids: incident,
                    detail: format!("共享边两侧 Face={}、{}；{}", a.0, b.0, arc_evidence),
                });
            }
            n if n > 2 => features.push(TopoGeomFeature {
                kind: TopoGeomFeatureKind::NonManifoldEdge,
                entity_id: edge.id, entity_kind: "Edge",
                related_entity_ids: incident.clone(),
                detail: format!("关联 {} 个 Face", n),
            }),
            _ => {}
        }
    }

    // Pairwise analytic surface relations. All tests are invariant under a
    // uniform change of length unit; positional tolerance is taken from the
    // two source faces and a scale-relative numerical floor.
    // Build connected-face components so coincident axes in two unrelated
    // solids are not reported as a relationship inside one part.
    let mut face_components = HashMap::<TopologyId, usize>::new();
    let mut next_component = 0usize;
    for face in &brep.faces {
        if face_components.contains_key(&face.id) { continue; }
        let mut stack = vec![face.id];
        face_components.insert(face.id, next_component);
        while let Some(current) = stack.pop() {
            if let Some(neighbours) = face_neighbours.get(&current) {
                for neighbour in neighbours {
                    if !face_components.contains_key(neighbour) {
                        face_components.insert(*neighbour, next_component);
                        stack.push(*neighbour);
                    }
                }
            }
        }
        next_component += 1;
    }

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
                if face_components.get(&first_id) != face_components.get(&second_id) { continue; }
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
        for (face_a, neighbours) in &face_neighbours {
            for face_b in neighbours {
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
    let mut transition_boundaries = BTreeMap::<TopologyId, BTreeMap<TopologyId, Vec<TopologyId>>>::new();
    for (&edge, incident) in &edge_faces {
        if incident.len()!=2 || incident[0]==incident[1] {continue;}
        transition_boundaries.entry(incident[0]).or_default().entry(incident[1]).or_default().push(edge);
        transition_boundaries.entry(incident[1]).or_default().entry(incident[0]).or_default().push(edge);
    }

    // Transition-face candidates are evidence-based, not asserted manufacturing
    // intent. A toroidal face with at least two neighbours is a strong fillet
    // candidate. A planar face between two non-parallel planar neighbours is a
    // chamfer candidate; ambiguous cases are left unclassified.
    for face in &brep.faces {
        let neighbours: Vec<_> = face_neighbours.get(&face.id)
            .into_iter().flatten().filter_map(|id| faces.get(id).copied()).collect();
        if neighbours.len() < 2 { continue; }
        match &face.surface {
            SurfaceGeometry::Torus { major_radius, minor_radius, .. } => {
                if !major_radius.is_finite() || !minor_radius.is_finite() ||
                    *minor_radius<=0.0 || *major_radius<=*minor_radius {continue;}
                let Some(boundaries)=transition_boundaries.get(&face.id) else{continue;};
                // A torus connecting two hosts with G1 on every shared edge
                // is stronger evidence than the carrier alone. Sharp or
                // unresolved seams must not be promoted to fillets.
                if !two_smooth_hosts(boundaries,edge_adjacencies) {continue;}
                features.push(TopoGeomFeature {
                    kind: TopoGeomFeatureKind::FilletTransitionFace,
                    entity_id: face.id, entity_kind: "Face",
                    related_entity_ids: boundaries.keys().copied().collect(),
                    detail: format!("圆环面 R={:.6}；两个相邻面均具有逐边 G1 光顺证据；仍为过渡候选，未确认加工用途", minor_radius),
                });
            }
            SurfaceGeometry::Plane { normal, .. } => {
                let adjacent_planes: Vec<_> = neighbours.iter()
                    .filter_map(|other| surface_plane(&other.surface)).collect();
                if neighbours.len() == 2 && adjacent_planes.len() == 2 {
                    let n = normalized(normal.0);
                    let non_parallel = n.is_some_and(|n| adjacent_planes.iter().any(|p| !parallel(n, p.normal, 1.0e-5)));
                    let distinct_directions = adjacent_planes.iter().enumerate().any(|(i, a)| {
                        adjacent_planes.iter().skip(i + 1).any(|b| !parallel(a.normal, b.normal, 1.0e-5))
                    });
                    let sharp_boundaries=transition_boundaries.get(&face.id)
                        .is_some_and(|boundaries|two_consistent_sharp_hosts(boundaries,edge_adjacencies));
                    if non_parallel && distinct_directions && sharp_boundaries {
                        features.push(TopoGeomFeature {
                            kind: TopoGeomFeatureKind::ChamferTransitionFace,
                            entity_id: face.id, entity_kind: "Face",
                            related_entity_ids: neighbours.iter().map(|item| item.id).collect(),
                            detail: format!("平面过渡区连接 {} 个相互不平行的邻接面；作为倒角候选，需结合截面宽度进一步确认", neighbours.len()),
                        });
                    }
                }
            }
            _ => {}
        }
    }

    features.sort_by_key(|feature| (feature.kind, feature.entity_id, feature.related_entity_ids.clone()));
    features
}

fn two_smooth_hosts(
    boundaries:&BTreeMap<TopologyId,Vec<TopologyId>>,
    adjacency:&BTreeMap<TopologyId,crate::feature_recognition::EdgeAdjacencyKind>,
)->bool {
    use crate::feature_recognition::EdgeAdjacencyKind::Smooth;
    boundaries.len()==2 && boundaries.values().all(|edges|
        !edges.is_empty() && edges.iter().all(|e|adjacency.get(e)==Some(&Smooth)))
}

fn two_consistent_sharp_hosts(
    boundaries:&BTreeMap<TopologyId,Vec<TopologyId>>,
    adjacency:&BTreeMap<TopologyId,crate::feature_recognition::EdgeAdjacencyKind>,
)->bool {
    use crate::feature_recognition::EdgeAdjacencyKind::{Convex,Concave};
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
        use crate::feature_recognition::EdgeAdjacencyKind::{Smooth,Convex,Concave,Unknown};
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
