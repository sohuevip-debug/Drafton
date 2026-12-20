//! Exact B-rep topology/geometric feature extraction for drawing preparation.
//! This module consumes CAD-IR B-rep entities only. It never reads tessellation.

use std::collections::BTreeSet;
use cad_ir::topology::TopologyId;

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
    ConvexFacePair,
    ConcaveFacePair,
    SmoothFacePair,
    UnknownDihedralFacePair,
    CoaxialFaces,
    SameDiameterCoaxialFaces,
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
            Self::ConvexFacePair => "凸邻接面组",
            Self::ConcaveFacePair => "凹邻接面组",
            Self::SmoothFacePair => "相切/光顺邻接面组",
            Self::UnknownDihedralFacePair => "二面角未定邻接面组",
            Self::CoaxialFaces => "同轴圆柱面（不限直径）",
            Self::SameDiameterCoaxialFaces => "同轴同径圆柱面",
            Self::CoplanarFaces => "共面（法线同向）",
            Self::ParallelFaces => "平行面",
            Self::PerpendicularFaces => "垂直面",
            Self::ParallelAxes => "平行轴线",
            Self::PerpendicularAxes => "轴线方向垂直",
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
            | Self::UnknownDihedralEdge | Self::ConvexFacePair | Self::ConcaveFacePair
            | Self::SmoothFacePair | Self::UnknownDihedralFacePair => "面邻接与二面角",
            Self::CoaxialFaces | Self::SameDiameterCoaxialFaces | Self::CoplanarFaces | Self::ParallelFaces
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

