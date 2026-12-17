//! Exact B-rep topology/geometric feature extraction for drawing preparation.
//! This pass consumes CAD-IR B-rep entities only; tessellated geometry is never inspected.

use cad_ir::topology::{BRepTopology, CurveGeometry, SurfaceGeometry, TopologyId};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum TopoGeomFeatureKind {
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
}

impl TopoGeomFeatureKind {
    pub const fn label(self) -> &'static str {
        match self {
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
        }
    }

    pub const fn group(self) -> &'static str {
        match self {
            Self::PlaneFace | Self::CylinderFace | Self::ConeFace | Self::SphereFace
            | Self::TorusFace | Self::BSplineFace | Self::OtherSurfaceFace => "曲面类型",
            Self::LineEdge | Self::CircleEdge | Self::EllipseEdge | Self::BSplineEdge
            | Self::OtherCurveEdge => "曲线类型",
            Self::OuterLoop | Self::InnerLoop | Self::OpenLoop
            | Self::ClosedWire | Self::OpenWire => "边界与轮廓",
            Self::BoundaryEdge | Self::ManifoldEdge | Self::NonManifoldEdge => "拓扑连接",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TopoGeomFeature {
    pub kind: TopoGeomFeatureKind,
    pub entity_id: TopologyId,
    pub entity_kind: &'static str,
    /// Human-readable, unit-neutral geometry/topology facts for inspection.
    pub detail: String,
}

pub fn recognize_topology_features(brep: &BRepTopology) -> Vec<TopoGeomFeature> {
    let mut features = Vec::new();

    for face in &brep.faces {
        let kind = match &face.surface {
            SurfaceGeometry::Plane { .. } => TopoGeomFeatureKind::PlaneFace,
            SurfaceGeometry::Cylinder { .. } => TopoGeomFeatureKind::CylinderFace,
            SurfaceGeometry::Cone { .. } => TopoGeomFeatureKind::ConeFace,
            SurfaceGeometry::Sphere { .. } => TopoGeomFeatureKind::SphereFace,
            SurfaceGeometry::Torus { .. } => TopoGeomFeatureKind::TorusFace,
            SurfaceGeometry::BSpline(_) => TopoGeomFeatureKind::BSplineFace,
            SurfaceGeometry::Other { .. } => TopoGeomFeatureKind::OtherSurfaceFace,
        };
        let detail = match &face.surface {
            SurfaceGeometry::Cylinder { radius, .. } => format!("半径 {:.6}；Wire {}；周期 U={} V={}", radius, face.wires.len(), face.u_periodic, face.v_periodic),
            SurfaceGeometry::Cone { semi_angle, .. } => format!("半锥角 {:.6} rad；Wire {}", semi_angle, face.wires.len()),
            SurfaceGeometry::Sphere { radius, .. } => format!("半径 {:.6}；Wire {}", radius, face.wires.len()),
            SurfaceGeometry::Torus { major_radius, minor_radius, .. } => format!("主半径 {:.6}；次半径 {:.6}", major_radius, minor_radius),
            SurfaceGeometry::BSpline(surface) => format!("次数 U={} V={}；周期 U={} V={}", surface.u_degree, surface.v_degree, surface.u_periodic, surface.v_periodic),
            _ => format!("Wire {}；周期 U={} V={}", face.wires.len(), face.u_periodic, face.v_periodic),
        };
        features.push(TopoGeomFeature { kind, entity_id: face.id, entity_kind: "Face", detail });
    }

    for edge in &brep.edges {
        let kind = match &edge.curve {
            CurveGeometry::Line { .. } => TopoGeomFeatureKind::LineEdge,
            CurveGeometry::Circle { .. } => TopoGeomFeatureKind::CircleEdge,
            CurveGeometry::Ellipse { .. } => TopoGeomFeatureKind::EllipseEdge,
            CurveGeometry::BSpline(_) => TopoGeomFeatureKind::BSplineEdge,
            CurveGeometry::Other { .. } => TopoGeomFeatureKind::OtherCurveEdge,
        };
        let detail = match &edge.curve {
            CurveGeometry::Circle { radius, .. } => format!("半径 {:.6}；闭合={}；端点数={}", radius, edge.is_closed, edge.vertices.len()),
            CurveGeometry::Ellipse { major_radius, minor_radius, .. } => format!("长半轴 {:.6}；短半轴 {:.6}", major_radius, minor_radius),
            CurveGeometry::BSpline(curve) => format!("次数={}；控制点={}；周期={}", curve.degree, curve.control_points.len(), curve.periodic),
            _ => format!("闭合={}；端点数={}；参数区间 [{:.6}, {:.6}]", edge.is_closed, edge.vertices.len(), edge.range.start, edge.range.end),
        };
        features.push(TopoGeomFeature { kind, entity_id: edge.id, entity_kind: "Edge", detail });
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
            kind,
            entity_id: boundary_loop.id,
            entity_kind: "Loop",
            detail: format!("所属 Face={}；Coedge 数={}；闭合={}", boundary_loop.face.0, boundary_loop.coedges.len(), boundary_loop.is_closed),
        });
    }

    for wire in &brep.wires {
        let kind = if wire.is_closed { TopoGeomFeatureKind::ClosedWire } else { TopoGeomFeatureKind::OpenWire };
        let edge_count = if wire.edge_uses.is_empty() { wire.edges.len() } else { wire.edge_uses.len() };
        features.push(TopoGeomFeature {
            kind,
            entity_id: wire.id,
            entity_kind: "Wire",
            detail: format!("Edge 数={}；闭合={}", edge_count, wire.is_closed),
        });
    }

    let mut edge_face_count = std::collections::BTreeMap::<TopologyId, usize>::new();
    for incidence in brep.edge_incidence() {
        edge_face_count.insert(incidence.edge, incidence.faces.iter().copied().collect::<std::collections::BTreeSet<_>>().len());
    }
    for edge in &brep.edges {
        match edge_face_count.get(&edge.id).copied().unwrap_or(0) {
            1 => features.push(TopoGeomFeature {
                kind: TopoGeomFeatureKind::BoundaryEdge,
                entity_id: edge.id,
                entity_kind: "Edge",
                detail: "仅关联一个 Face，是开放壳边界候选".into(),
            }),
            2 => {
                let adjacent_faces = brep.edge_incidence().into_iter()
                    .find(|incidence| incidence.edge == edge.id)
                    .map(|incidence| incidence.faces.into_iter().map(|face| face.0.to_string()).collect::<Vec<_>>())
                    .unwrap_or_default();
                features.push(TopoGeomFeature {
                    kind: TopoGeomFeatureKind::ManifoldEdge,
                    entity_id: edge.id,
                    entity_kind: "Edge",
                    detail: format!("连接两个 Face：{}", adjacent_faces.join(", ")),
                });
            }
            n if n > 2 => features.push(TopoGeomFeature {
                kind: TopoGeomFeatureKind::NonManifoldEdge,
                entity_id: edge.id,
                entity_kind: "Edge",
                detail: format!("关联 {} 个 Face", n),
            }),
            _ => {}
        }
    }

    features.sort_by_key(|feature| (feature.kind, feature.entity_id));
    features
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_brep_has_no_topology_features() {
        let brep = BRepTopology {
            vertices: vec![], edges: vec![], wires: vec![], loops: vec![], coedges: vec![],
            faces: vec![], shells: vec![], solids: vec![], regions: vec![], bodies: vec![], compounds: vec![],
        };
        assert!(recognize_topology_features(&brep).is_empty());
    }
}
