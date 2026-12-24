//! Draftwright/Quiddity B-Rep feature recognition adapter.
//!
//! This adapter consumes only CAD-IR B-Rep topology. TriangleMesh and faceted-only
//! representations are deliberately excluded. Geometry is converted into Haecceity's
//! immutable B-Rep model while preserving CAD-IR face order and stable topology IDs.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;

use cad_ir::topology::{
    BRepCoedge, BRepFace, BRepLoop, BRepParameterFrames, BRepTopology, BRepWire, Curve2D, CurveGeometry, Orientation, ParameterFrame3, Point3, SurfaceGeometry, TopologyId,
};
use serde_json::Value;

use quiddity::kernel::brep::{Arc as BrepArc, Edge, Face, Loop, Part, Pcurve, Solid};
use quiddity::kernel::geom::{self, Curve, Frame, Surface};
use quiddity::kernel::nurbs::{NurbsCurve, NurbsSurface};
use quiddity::kernel::sampling::sample_edge;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum FeatureCategory {
    GeometryTopology,
    Holes,
    Shafts,
    Slots,
    Pockets,
    Bosses,
    EdgeTreatments,
    Patterns,
    Other,
}

impl FeatureCategory {
    pub const ALL: [Self; 9] = [
        Self::GeometryTopology,
        Self::Holes,
        Self::Shafts,
        Self::Slots,
        Self::Pockets,
        Self::Bosses,
        Self::EdgeTreatments,
        Self::Patterns,
        Self::Other,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::GeometryTopology => "几何/拓扑",
            Self::Holes => "孔类",
            Self::Shafts => "轴类",
            Self::Slots => "槽类",
            Self::Pockets => "型腔类",
            Self::Bosses => "凸台/台阶",
            Self::EdgeTreatments => "倒角/圆角",
            Self::Patterns => "阵列/重复",
            Self::Other => "薄壁/其他",
        }
    }

    pub fn from_family(family: &str) -> Self {
        match machining_selector_family(family) {
            "holes" | "countersinks" | "double_d_bores" | "circular_blind_steps"
            | "modelled_threads" => Self::Holes,

            "turned_steps" | "turned_bodies" | "cylindrical_profiles" | "flats"
            | "grooves" | "annular_grooves" | "face_grooves" | "round_grooves"
            | "tapers" | "v_grooves" | "helical_springs" => Self::Shafts,

            "slots" | "oriented_slots" | "rectangular_blind_slots"
            | "round_bottom_blind_slots" | "semicircular_blind_slots"
            | "channels" | "v_channels" | "rectangular_through_notches"
            | "through_notches" => Self::Slots,

            "pockets" | "prismatic_pockets" | "edge_open_circular_pockets"
            | "edge_open_prismatic_recesses" | "section_recesses"
            | "section_passages" | "passages" | "prismatic_through_cuts"
            | "interior_voids" | "cylindrical_pockets" | "cylindrical_passages"
            | "cylindrical_channels" | "cylindrical_seats" => Self::Pockets,

            "bosses" | "polygonal_bosses" | "polygonal_stock" | "pads"
            | "through_steps" | "local_steps" | "angled_steps" | "paired_ramp_steps"
            | "oblique_through_steps" | "polygonal_oblique_through_steps"
            | "step_levels" | "risers" | "gusset_ribs" | "plates" => Self::Bosses,

            "chamfers" | "oriented_chamfers" | "internal_bevels" | "fillets"
            | "blends" | "fillet_chains" | "fillet_groups" => Self::EdgeTreatments,

            "hole_patterns" | "slot_patterns" | "pocket_patterns"
            | "circular_face_patterns" | "oriented_slot_patterns"
            | "section_recess_patterns" | "repeating_radial_profiles"
            | "gusset_rib_patterns" => Self::Patterns,

            _ => Self::Other,
        }
    }
}

pub fn family_label(family: &str) -> &str {
    match family {
        "native_bore_wall" => "OCCT 圆柱孔壁证据",
        "native_counterbore" => "OCCT 沉孔组合证据",
        "native_stepped_bore" => "OCCT 阶梯孔组合证据",
        "native_conical_blind" => "OCCT 锥底盲孔组合证据",
        "native_countersink" => "OCCT 锥形扩口组合证据",
        "native_countersunk_drill_blind" => "OCCT 扩口锥底盲孔组合证据",
        "native_shaft_wall" => "OCCT 圆柱轴壁证据",
        "native_stepped_shaft" => "OCCT 阶梯轴外轮廓证据",
        "native_mixed_external_profile" => "OCCT 混合外回转轮廓",
        "native_mixed_internal_profile" => "OCCT 混合内回转轮廓",
        "native_open_straight_slot" => "OCCT/AAG 两端开放直槽",
        "native_blind_end_slot" => "OCCT/AAG 单端开放直槽",
        "native_convex_polygon_pocket" => "OCCT/AAG 封闭凸多边形型腔",
        "native_rectangular_pocket" => "OCCT/AAG 封闭矩形型腔",
        "native_rounded_blind_end_slot_candidate" => "OCCT/AAG 单圆端开放槽候选（圆弧方向未复核）",
        "native_axial_keyseat_candidate" => "OCCT/AAG 轴向键槽几何候选（实体侧及端部未复核）",
        "native_rounded_through_slot_candidate" => "OCCT/AAG 圆端无底贯通槽候选（圆弧方向未复核）",
        "native_rounded_pocket_candidate" => "OCCT/AAG 双圆端型腔候选（圆弧方向未复核）",
        "native_annular_recess" => "OCCT 矩形环槽几何证据",
        "native_external_taper" => "OCCT 外圆锥过渡证据",
        "native_v_annular_recess" => "OCCT V 形环槽几何证据",
        "native_round_annular_recess" => "OCCT 外圆底环槽几何证据",
        "native_internal_round_recess" => "OCCT 内圆底环槽几何证据",
        "holes" => "孔（全部）",
        "turned_external_cone" => "含外锥段回转体",
        "turned_internal_cone" => "含内锥段回转体",
        "turned_with_bores" => "含内孔回转体",
        "fillet_convex" => "凸侧圆角",
        "fillet_concave" => "凹侧圆角",
        "fillet_turned" => "回转圆角",
        "chamfer_turned" => "回转倒角",
        "hole_pattern_linear" => "直线孔阵列",
        "hole_pattern_grid" => "矩形网格孔阵列",
        "hole_pattern_rectangle" => "矩形孔组",
        "hole_pattern_circle" => "圆周孔阵列",
        "hole_through" => "通孔",
        "hole_blind" => "盲孔",
        "hole_counterbore" => "沉孔",
        "hole_countersink" => "孔内沉头",
        "hole_spotface" => "锪平",
        "hole_additional_steps" => "多阶孔（附加台阶）",
        "hole_unknown_bottom" => "孔底未判定",
        "recess_pocket" => "封闭型腔",
        "recess_rectangular_pocket" => "矩形型腔",
        "recess_circular_pocket" => "圆形型腔",
        "recess_obround_pocket" => "圆端型腔",
        "recess_polygonal_pocket" => "多边形型腔",
        "recess_edge_open" => "开放凹腔",
        "recess_passage" => "贯通通道",
        "recess_channel" => "开放槽道",
        "recess_rectangular_channel" => "矩形开放槽道",
        "recess_obround_channel" => "圆端开放槽道",
        "countersinks" => "沉头/锥孔",
        "double_d_bores" => "双D孔",
        "circular_blind_steps" => "圆形盲台阶",
        "hole_patterns" => "孔阵列",
        "circular_face_patterns" => "圆周面阵列",
        "oriented_slot_patterns" => "定向槽阵列",
        "section_recess_patterns" => "凹腔阵列",
        "modelled_threads" => "实体螺纹",
        "turned_bodies" => "回转体/轴",
        "turned_steps" => "阶梯轴段",
        "cylindrical_profiles" => "圆柱轮廓",
        "grooves" | "annular_grooves" => "环槽",
        "round_grooves" => "圆底环槽",
        "face_grooves" => "端面槽",
        "tapers" => "锥面/锥度",
        "v_grooves" => "V 形槽",
        "flats" => "铣扁面",
        "helical_springs" => "螺旋弹簧",
        "slots" => "槽",
        "oriented_slots" => "斜向槽",
        "rectangular_blind_slots" => "矩形盲槽",
        "round_bottom_blind_slots" => "圆底盲槽",
        "semicircular_blind_slots" => "半圆盲槽",
        "channels" | "cylindrical_channels" => "槽道",
        "v_channels" => "V 形槽道",
        "through_notches" | "rectangular_through_notches" => "贯通缺口",
        "slot_patterns" => "槽阵列",
        "pockets" | "prismatic_pockets" | "section_recesses" => "型腔",
        "section_passages" | "passages" | "cylindrical_passages" => "通道/贯穿通路",
        "prismatic_through_cuts" => "棱柱贯通切口",
        "cylindrical_pockets" => "圆柱型腔",
        "cylindrical_seats" => "圆柱座孔",
        "edge_open_circular_pockets" => "开放圆形型腔",
        "edge_open_prismatic_recesses" => "开放棱柱凹腔",
        "pocket_patterns" => "型腔阵列",
        "bosses" => "凸台",
        "polygonal_bosses" => "多边形凸台",
        "polygonal_stock" => "多边形毛坯",
        "pads" => "凸垫",
        "through_steps" => "贯通台阶",
        "local_steps" => "局部台阶",
        "angled_steps" => "斜台阶",
        "paired_ramp_steps" => "成对斜坡台阶",
        "oblique_through_steps" => "斜向贯通台阶",
        "polygonal_oblique_through_steps" => "斜向多边形台阶",
        "step_levels" => "台阶层级",
        "risers" => "立壁/台阶侧壁",
        "gusset_ribs" | "gusset_rib_patterns" => "筋板",
        "plates" => "板件",
        "chamfers" => "倒角",
        "oriented_chamfers" => "定向倒角",
        "internal_bevels" => "内倒角",
        "fillets" | "blends" => "圆角/过渡",
        "fillet_chains" | "fillet_groups" => "圆角链/圆角组",
        "repeating_radial_profiles" => "重复径向轮廓",
        "thin_wall_bodies" => "薄壁体",
        "sheet_metal_bodies" => "钣金体",
        "freeform_surfaces" => "自由曲面",
        "interior_voids" => "内部空腔",
        _ => family,
    }
}

pub const MACHINING_MENU_GROUPS: &[(&str, &[&str])] = &[
("孔类", &["holes", "hole_through", "hole_blind", "hole_counterbore", "hole_countersink", "hole_spotface", "hole_additional_steps", "hole_unknown_bottom", "countersinks", "double_d_bores", "circular_blind_steps", "modelled_threads"]),
("轴类", &["turned_bodies", "turned_external_cone", "turned_internal_cone", "turned_with_bores", "turned_steps", "cylindrical_profiles", "flats", "grooves", "annular_grooves", "face_grooves", "round_grooves", "tapers", "v_grooves", "helical_springs"]),
("槽类", &["slots", "oriented_slots", "recess_channel", "recess_rectangular_channel", "recess_obround_channel", "semicircular_blind_slots", "v_channels", "rectangular_through_notches"]),
("型腔类", &["section_recesses", "recess_pocket", "recess_rectangular_pocket", "recess_circular_pocket", "recess_obround_pocket", "recess_polygonal_pocket", "recess_edge_open", "recess_passage", "prismatic_through_cuts", "interior_voids"]),
("凸台/台阶", &["bosses", "polygonal_bosses", "polygonal_stock", "pads", "through_steps", "local_steps", "angled_steps", "paired_ramp_steps", "oblique_through_steps", "polygonal_oblique_through_steps", "gusset_ribs", "plates"]),
("倒角/圆角", &["chamfers", "chamfer_turned", "oriented_chamfers", "internal_bevels", "fillets", "fillet_convex", "fillet_concave", "fillet_turned", "blends", "fillet_chains", "fillet_groups"]),
("阵列/重复", &["hole_patterns", "hole_pattern_linear", "hole_pattern_grid", "hole_pattern_rectangle", "hole_pattern_circle", "slot_patterns", "pocket_patterns", "circular_face_patterns", "section_recess_patterns", "gusset_rib_patterns"]),
("薄壁/其他", &["thin_wall_bodies", "sheet_metal_bodies", "freeform_surfaces"]),
];

#[cfg(test)]
#[test]
fn machining_menu_covers_pinned_native_physical_families() {
    use quiddity::evidence_view::{PHYSICAL_FAMILIES, RECESS_SOURCE_FAMILIES};
    let selectors: BTreeSet<&str> = MACHINING_MENU_GROUPS.iter()
        .flat_map(|(_, families)| families.iter().copied()).collect();
    for family in PHYSICAL_FAMILIES {
        // Aggregated sources are represented by section_recesses, not duplicate records.
        let published = if RECESS_SOURCE_FAMILIES.contains(&family) {
            "section_recesses"
        } else {
            family
        };
        match quiddity_record_role(published, &serde_json::json!({})) {
            QuiddityRecordRole::Feature => assert!(selectors.contains(published), "missing menu: {published}"),
            QuiddityRecordRole::SupportingEvidence => assert!(!selectors.contains(published), "support shown as machining feature: {published}"),
            _ => panic!("unhandled original family: {published}"),
        }
    }
}

/// UI views over native published records, never new physical occurrences.
pub fn machining_selector_family(selector: &str) -> &str {
    match selector {
        "turned_external_cone" => "turned_bodies",
        "turned_internal_cone" => "turned_bodies",
        "turned_with_bores" => "turned_bodies",
        "fillet_convex" => "fillets",
        "fillet_concave" => "fillets",
        "fillet_turned" => "fillets",
        "chamfer_turned" => "chamfers",
        "hole_pattern_linear" => "hole_patterns",
        "hole_pattern_grid" => "hole_patterns",
        "hole_pattern_rectangle" => "hole_patterns",
        "hole_pattern_circle" => "hole_patterns",
        "hole_through" => "holes",
        "hole_blind" => "holes",
        "hole_counterbore" => "holes",
        "hole_countersink" => "holes",
        "hole_spotface" => "holes",
        "hole_additional_steps" => "holes",
        "hole_unknown_bottom" => "holes",
        "recess_pocket" => "section_recesses",
        "recess_rectangular_pocket" => "section_recesses",
        "recess_circular_pocket" => "section_recesses",
        "recess_obround_pocket" => "section_recesses",
        "recess_polygonal_pocket" => "section_recesses",
        "recess_edge_open" => "section_recesses",
        "recess_passage" => "section_recesses",
        "recess_channel" => "section_recesses",
        "recess_rectangular_channel" => "section_recesses",
        "recess_obround_channel" => "section_recesses",
        _ => selector,
    }
}

/// Match only Quiddity 0.7.3 published record fields and native enum variants.
pub fn machining_selector_matches(selector: &str, family: &str, record: &Value) -> bool {
    if machining_selector_family(selector) != family {
        return false;
    }
    let bottom = record.get("bottom").and_then(Value::as_str);
    let classification = record.get("classification");
    let kind = classification.and_then(|c| c.get("feature_kind")).and_then(Value::as_str);
    let shape = classification.and_then(|c| c.get("section_shape")).and_then(Value::as_str);
    let has_object = |key: &str| record.get(key).is_some_and(Value::is_object);
    let has_steps = |key: &str| record.get(key).and_then(Value::as_array).is_some_and(|v| !v.is_empty());
    let profile_has = |side: &str, segment: &str| record.get("profile").and_then(Value::as_array)
        .is_some_and(|segments| segments.iter().any(|s| s.get("side").and_then(Value::as_str) == Some(side)
            && s.get("kind").and_then(Value::as_str) == Some(segment)));
    // Deserialize the original untagged enum, rather than guessing from pitch or coordinates.
    let hole_pattern = || serde_json::from_value::<quiddity::HolePattern>(record.clone()).ok();
    match selector {
        "turned_external_cone" => profile_has("external", "cone"),
        "turned_internal_cone" => profile_has("internal", "cone"),
        "turned_with_bores" => has_steps("bores"),
        "fillet_convex" => record.get("side").and_then(Value::as_str) == Some("convex"),
        "fillet_concave" => record.get("side").and_then(Value::as_str) == Some("concave"),
        "fillet_turned" => record.get("turned").and_then(Value::as_bool) == Some(true),
        "chamfer_turned" => record.get("turned").and_then(Value::as_bool) == Some(true),
        "hole_pattern_linear" => matches!(hole_pattern(), Some(quiddity::HolePattern::LinearArray { .. })),
        "hole_pattern_grid" => matches!(hole_pattern(), Some(quiddity::HolePattern::RectGrid { .. })),
        "hole_pattern_rectangle" => matches!(hole_pattern(), Some(quiddity::HolePattern::RectangularHoleSet { .. })),
        "hole_pattern_circle" => matches!(hole_pattern(), Some(quiddity::HolePattern::BoltCircle { .. })),
        "hole_through" => bottom == Some("through"),
        "hole_blind" => matches!(bottom, Some("flat" | "drill_point")),
        "hole_counterbore" => has_object("cbore"),
        "hole_countersink" => has_object("csink"),
        "hole_spotface" => has_object("spotface"),
        "hole_additional_steps" => has_steps("outer_steps") || has_steps("far_steps"),
        "hole_unknown_bottom" => bottom == Some("unknown"),
        "recess_pocket" => kind == Some("pocket"),
        "recess_rectangular_pocket" => kind == Some("pocket") && shape == Some("rectangular"),
        "recess_circular_pocket" => kind == Some("pocket") && shape == Some("circular"),
        "recess_obround_pocket" => kind == Some("pocket") && shape == Some("obround"),
        "recess_polygonal_pocket" => kind == Some("pocket") && matches!(shape, Some("polygonal" | "triangular" | "hexagonal")),
        "recess_edge_open" => kind == Some("edge_open_recess"),
        "recess_passage" => kind == Some("passage"),
        "recess_channel" => kind == Some("channel"),
        "recess_rectangular_channel" => kind == Some("channel") && shape == Some("rectangular"),
        "recess_obround_channel" => kind == Some("channel") && shape == Some("obround"),
        _ => true,
    }
}

#[cfg(test)]
#[test]
fn native_subtype_filters_preserve_evidence_semantics() {
    let hole = serde_json::json!({"bottom":"through","cbore":{"diameter":12.0},"csink":null,
        "spotface":null,"outer_steps":[],"far_steps":[{"diameter":14.0}]});
    assert!(machining_selector_matches("hole_through", "holes", &hole));
    assert!(machining_selector_matches("hole_counterbore", "holes", &hole));
    assert!(machining_selector_matches("hole_additional_steps", "holes", &hole));
    assert!(!machining_selector_matches("hole_blind", "holes", &hole));
    assert!(!machining_selector_matches("hole_countersink", "holes", &hole));
    assert!(!machining_selector_matches("hole_through", "countersinks", &hole));
    let unknown = serde_json::json!({"bottom":"unknown"});
    assert!(!machining_selector_matches("hole_blind", "holes", &unknown));
    assert!(machining_selector_matches("hole_unknown_bottom", "holes", &unknown));
    let pocket = serde_json::json!({"classification":{"feature_kind":"pocket","section_shape":"rectangular"}});
    assert!(machining_selector_matches("recess_rectangular_pocket", "section_recesses", &pocket));
    assert!(!machining_selector_matches("recess_rectangular_channel", "section_recesses", &pocket));
    assert!(!machining_selector_matches("recess_pocket", "section_recesses", &serde_json::json!({"reason":"unsupported_support_geometry"})));
    let channel = serde_json::json!({"classification":{"feature_kind":"channel","section_shape":"obround"}});
    assert!(machining_selector_matches("recess_obround_channel", "section_recesses", &channel));
    assert!(!machining_selector_matches("recess_obround_pocket", "section_recesses", &channel));
}

#[cfg(test)]
#[test]
fn native_profile_treatment_and_pattern_filters() {
    let turned = serde_json::json!({"profile":[{"kind":"cone","side":"external"}],"bores":[]});
    assert!(machining_selector_matches("turned_external_cone","turned_bodies",&turned));
    assert!(!machining_selector_matches("turned_internal_cone","turned_bodies",&turned));
    assert!(!machining_selector_matches("turned_with_bores","turned_bodies",&turned));
    let fillet = serde_json::json!({"side":"concave","turned":true});
    assert!(machining_selector_matches("fillet_concave","fillets",&fillet));
    assert!(machining_selector_matches("fillet_turned","fillets",&fillet));
    assert!(!machining_selector_matches("fillet_convex","fillets",&fillet));
    assert!(!machining_selector_matches("chamfer_turned","fillets",&fillet));
    assert!(!machining_selector_matches("chamfer_turned","chamfers",&serde_json::json!({})));
    // Use the pinned original typed enum as the fixture, not invented geometry.
    let linear = serde_json::json!({"holes":[],"pitch":5.0,"direction":[1.0,0.0,0.0]});
    assert!(machining_selector_matches("hole_pattern_linear","hole_patterns",&linear));
    assert!(!machining_selector_matches("hole_pattern_circle","hole_patterns",&linear));
    let circle = serde_json::json!({"holes":[],"diameter":20.0,"center":[0.0,0.0,0.0]});
    assert!(machining_selector_matches("hole_pattern_circle","hole_patterns",&circle));
    assert!(!machining_selector_matches("hole_pattern_linear","hole_patterns",&circle));
    assert!(!machining_selector_matches("hole_pattern_circle","hole_patterns",&serde_json::json!({"diameter":20.0})));
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoundaryContinuity {
    Tangent,
    Corner,
    Unknown,
    Branched,
}

impl BoundaryContinuity {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Tangent => "切向连续",
            Self::Corner => "存在转角",
            Self::Unknown => "连续性未知",
            Self::Branched => "边界存在分叉",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionBoundaryChain {
    pub edge_ids: Vec<TopologyId>,
    pub start_vertex: Option<TopologyId>,
    pub end_vertex: Option<TopologyId>,
    pub closed: bool,
    pub continuity: BoundaryContinuity,
    pub junction_count: usize,
    pub unknown_junction_count: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FeatureRelationKind {
    PatternMember,
    FilletChainMember,
    FilletGroupMember,
    CoaxialHoleAxis,
}

impl FeatureRelationKind {
    pub const fn label(self) -> &'static str {
        match self {
            Self::PatternMember => "阵列成员",
            Self::FilletChainMember => "圆角链成员",
            Self::FilletGroupMember => "圆角组成员",
            Self::CoaxialHoleAxis => "同轴孔组",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FeatureRelation {
    pub kind: FeatureRelationKind,
    pub related_feature_indices: Vec<usize>,
    pub detail: String,
}

#[derive(Clone, Debug)]
pub struct RecognizedFeature {
    /// EvidenceDocument position for evidence records; a disjoint adapter slot for recognition-only records.
    pub evidence_index: usize,
    /// Original recognition/6 record identity, present only for supplemental native publication.
    pub native_recognition_id: Option<String>,
    pub native_recognition_member_ids: Vec<String>,
    /// Position within the published family array.
    pub family_record_index: usize,
    pub family: String,
    pub category: FeatureCategory,
    pub parameters: Value,
    pub defining_face_indices: Vec<usize>,
    pub constituent_face_indices: Vec<usize>,
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub host_face_indices: Vec<usize>,
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub instance_face_group_indices: Vec<Vec<usize>>,
    pub defining_faces: Vec<TopologyId>,
    pub constituent_faces: Vec<TopologyId>,
    /// Context faces on the outside support surface; not part of the feature's material claim.
    pub host_faces: Vec<TopologyId>,
    /// Each group is one repeated physical instance, preserving Quiddity's group boundaries.
    pub instance_face_groups: Vec<Vec<TopologyId>>,
    /// Edge indices in the exact Haecceity/Quiddity edge order, when published by a record.
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub defining_edge_indices: Vec<usize>,
    pub defining_edges: Vec<TopologyId>,
    /// Local source tolerance used when comparing this feature's measured geometry.
    pub geometry_tolerance_mm: f64,
    /// Edges separating the recognised treatment face set from its support geometry.
    pub boundary_edges: Vec<TopologyId>,
    pub boundary_chains: Vec<TransitionBoundaryChain>,
    /// Original document-position member indices, in native member order.
    pub native_member_evidence_indices: Vec<usize>,
    /// Cross-record links (pattern membership, common drilling axis, turned profile).
    pub relations: Vec<FeatureRelation>,
}

#[derive(Clone, Debug, Default)]
pub struct GeometryTopologySummary {
    pub face_count: usize,
    pub edge_count: usize,
    pub vertex_count: usize,
    pub wire_count: Option<usize>,
    pub loop_count: usize,
    pub coedge_count: Option<usize>,
    pub shell_count: Option<usize>,
    pub solid_count: usize,
    pub region_count: Option<usize>,
    pub surface_counts: BTreeMap<String, usize>,
    pub curve_counts: BTreeMap<String, usize>,
    pub adjacency_pairs: usize,
    pub convex_adjacencies: usize,
    pub concave_adjacencies: usize,
    pub smooth_adjacencies: usize,
    pub unknown_adjacencies: usize,
    pub boundary_edges: usize,
    pub seam_edges: usize,
    pub ambiguous_edges: usize,
    pub non_manifold_edges: usize,
    pub unreferenced_edges: usize,
    pub connected_face_regions: usize,
    /// Per-definition scope of the original Haecceity measure predicates.
    pub native_relations_evaluated: bool,
    pub native_relation_eligible_faces: usize,
    pub native_relation_candidate_pairs: usize,
    pub native_relation_checked_pairs: usize,
    pub native_relation_skipped_groups: usize,
    pub native_relation_count: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum QuiddityRecordRole {
    Feature,
    SupportingEvidence,
    Refusal,
    Unknown,
}

fn quiddity_record_role(family: &str, record: &Value) -> QuiddityRecordRole {
    match family {
        "step_levels" | "risers" | "repeating_radial_profiles" =>
            QuiddityRecordRole::SupportingEvidence,
        "section_recess_source_refusals" | "modelled_thread_refusals"
        | "pad_refusals" | "pocket_refusals" | "prismatic_pocket_refusals"
        | "section_passage_refusals" | "slot_refusals" | "oriented_slot_refusals"
        | "reconciliation_refusals" | "polygonal_boss_refusals"
        | "integration_budget_refusals" => QuiddityRecordRole::Refusal,
        "section_recesses" | "interior_voids" if record.get("reason").is_some() =>
            QuiddityRecordRole::Refusal,
        "countersinks" | "holes" | "double_d_bores" | "bosses"
        | "polygonal_bosses" | "polygonal_stock" | "channels" | "slots"
        | "rectangular_blind_slots" | "round_bottom_blind_slots" | "grooves"
        | "flats" | "pockets" | "prismatic_pockets" | "edge_open_circular_pockets"
        | "edge_open_prismatic_recesses" | "section_recesses" | "pads"
        | "circular_face_patterns" | "turned_steps" | "chamfers"
        | "oriented_chamfers" | "angled_steps" | "paired_ramp_steps"
        | "gusset_ribs" | "through_steps" | "internal_bevels" | "local_steps"
        | "oblique_through_steps" | "polygonal_oblique_through_steps"
        | "circular_blind_steps" | "passages" | "oriented_slots" | "blends"
        | "fillets" | "plates" | "turned_bodies" | "thin_wall_bodies"
        | "interior_voids" | "freeform_surfaces" | "sheet_metal_bodies"
        | "modelled_threads" | "helical_springs" | "hole_patterns"
        | "gusset_rib_patterns" | "slot_patterns" | "pocket_patterns"
        | "oriented_slot_patterns" | "section_recess_patterns"
        | "fillet_chains" | "fillet_groups"
        // Keep this registry aligned with Draftwright's native recognition/6 FAMILIES.
        // A family omitted here is reported as Unknown and its accepted records disappear
        // from the manufacturing-feature inventory.
        | "cylindrical_profiles" | "face_grooves" | "annular_grooves"
        | "round_grooves" | "tapers" | "v_grooves"
        | "semicircular_blind_slots" | "v_channels" | "rectangular_through_notches"
        | "section_passages" | "prismatic_through_cuts"
        | "cylindrical_pockets" | "cylindrical_passages"
        | "cylindrical_channels" | "cylindrical_seats" =>
            QuiddityRecordRole::Feature,
        _ => QuiddityRecordRole::Unknown,
    }
}

/// Resolve Quiddity's document-position member links to accepted machining features.
/// Draftwright's bridge treats malformed/ambiguous member references as a refused record;
/// never silently publish a partial pattern or fillet-chain relationship.
fn resolve_evidence_members(
    members: &[usize],
    evidence_len: usize,
    evidence_to_result: &HashMap<usize, usize>,
    owner_result_index: usize,
) -> Result<Vec<usize>, String> {
    let mut seen = BTreeSet::new();
    let mut related = Vec::with_capacity(members.len());
    for member in members {
        if *member >= evidence_len {
            return Err(format!(
                "成员索引 {member} 超出 Quiddity Evidence features 数量 {evidence_len}。"
            ));
        }
        if !seen.insert(*member) {
            return Err(format!("成员索引 {member} 重复出现。"));
        }
        let Some(result_index) = evidence_to_result.get(member).copied() else {
            return Err(format!(
                "成员索引 {member} 未映射为已接受加工特征（可能是辅助证据、拒绝记录或未知 family）。"
            ));
        };
        if result_index == owner_result_index {
            return Err("组合记录不能把自身声明为成员。".into());
        }
        related.push(result_index);
    }
    if related.is_empty() {
        return Err("组合记录没有可解析的加工特征成员。".into());
    }
    // Preserve Quiddity's member order: array/pattern ordering is meaningful to
    // downstream drawing and inspection, so only uniqueness is enforced here.
    Ok(related)
}

fn member_relation_kind(family: &str) -> Option<FeatureRelationKind> {
    match family {
        "fillet_chains" => Some(FeatureRelationKind::FilletChainMember),
        "fillet_groups" => Some(FeatureRelationKind::FilletGroupMember),
        "hole_patterns" | "gusset_rib_patterns" | "slot_patterns"
        | "pocket_patterns" | "oriented_slot_patterns" | "section_recess_patterns" =>
            Some(FeatureRelationKind::PatternMember),
        _ => None,
    }
}

pub use super::evidence::SupportingEvidenceRecord;

#[derive(Clone, Debug, Default)]
pub struct BRepRecognition {
    pub topo_features: Vec<crate::topology::topology_features::TopoGeomFeature>,
    pub features: Vec<RecognizedFeature>,
    /// Evidence-only records (levels, risers, radial profiles) kept separate from features.
    pub supporting_evidence: Vec<SupportingEvidenceRecord>,
    pub topology: GeometryTopologySummary,
    pub diagnostics: Vec<String>,
    #[allow(dead_code)] // Retained recognition diagnostic.
    pub face_count: usize,
    pub candidate_count: usize,
    pub rejected_candidate_count: usize,
    pub recognizer_failure_count: usize,
    /// Present only after a successful native EvidenceDocument inventory audit.
    pub original_inventory_parity: Option<Value>,
    /// Independent native recognition/6 output, reused by headless evaluation.
    pub native_recognition_document: Option<quiddity::recognition::RecognitionDocument>,
    pub native_supplemental_parity: Option<Value>,
    /// Exact per-edge adjacency classes computed from the same converted B-rep
    /// used by the machining recognisers.
    pub edge_adjacencies: BTreeMap<TopologyId, EdgeAdjacencyKind>,
}

/// Geometry/topology-only pass for B-Reps whose length unit is unknown.
/// It deliberately does not run dimensional machining recognisers.
use crate::topology::brep_aag::{BrepAag,EdgeTopology};
#[allow(dead_code)] // Retained compatibility or diagnostic interface.
pub fn analyze_topology_only(brep: &BRepTopology) -> GeometryTopologySummary {
    summarize_raw_cad_ir_topology(brep)
}

pub use crate::topology::EdgeAdjacencyKind;

/// Per-edge dihedral classification from Quiddity's exact B-rep kernel.
/// Edge indices are mapped back through the unchanged CAD-IR edge order.
#[allow(dead_code)] // Retained compatibility or diagnostic interface.
pub fn classify_brep_adjacencies(
    brep: &BRepTopology,
    unit_scale_to_mm: f64,
) -> Result<BTreeMap<TopologyId, EdgeAdjacencyKind>, String> {
    if !unit_scale_to_mm.is_finite() || unit_scale_to_mm <= 0.0 {
        return Err("单位未确认，不能运行依赖几何公差的凸凹/相切判定。".into());
    }
    let graph=BrepAag::build(brep)?;
    classify_brep_adjacencies_with_aag(brep,&graph,unit_scale_to_mm)
}
pub fn classify_brep_adjacencies_with_aag(brep:&BRepTopology,graph:&BrepAag,unit_scale_to_mm:f64)
    ->Result<BTreeMap<TopologyId,EdgeAdjacencyKind>,String>{
    if !unit_scale_to_mm.is_finite()||unit_scale_to_mm<=0.0{return Err("Invalid B-Rep units".into());}
    let built=build_haecceity_part(brep,unit_scale_to_mm)?;
    Ok(classify_brep_adjacencies_from_part(graph,&built.part))
}

fn classify_brep_adjacencies_from_part(
    graph: &BrepAag,
    part: &Part,
) -> BTreeMap<TopologyId, EdgeAdjacencyKind> {
    let mut result = BTreeMap::new();
    for (&edge,incidence) in graph.edges() {
        if incidence.topology!=EdgeTopology::Manifold {continue;}
        let (Some(a),Some(b),Some(source_edge_index))=(
            graph.face_index(incidence.faces[0]),graph.face_index(incidence.faces[1]),graph.edge_index(edge)
        )else{continue;};
        // Part::arc is intentionally a face-pair aggregate: it returns Unknown
        // when the pair's shared edges disagree. For a genuinely per-edge result,
        // accept that aggregate only when this pair shares exactly this one edge.
        // Multi-edge face pairs remain Unknown rather than copying one pair result
        // onto several geometrically distinct boundaries.
        let shared_edges = part.shared_edges(a, b);
        let kind = if shared_edges.len() != 1 || shared_edges[0] != source_edge_index {
            EdgeAdjacencyKind::Unknown
        } else {
            match part.arc(a, b) {
                Some(BrepArc::Convex) => EdgeAdjacencyKind::Convex,
                Some(BrepArc::Concave) => EdgeAdjacencyKind::Concave,
                Some(BrepArc::Smooth) => EdgeAdjacencyKind::Smooth,
                Some(BrepArc::Unknown) | None => EdgeAdjacencyKind::Unknown,
                _ => EdgeAdjacencyKind::Unknown,
            }
        };
        result.insert(edge, kind);
    }
    result
}

/// Map kernel classifications to the source IDs established by build_haecceity_part.
/// No geometric relationship is inferred by this presentation layer.
fn map_part_topology(brep: &BRepTopology, graph: &BrepAag, part: &Part,
    adjacency: &BTreeMap<TopologyId, EdgeAdjacencyKind>,
) -> Result<Vec<crate::topology::topology_features::TopoGeomFeature>, String> {
    use crate::topology::topology_features::{TopoGeomFeature, TopoGeomFeatureKind as K};
    crate::step_upstream::validate_ordered_domain(brep,part)?;
    let mut out = Vec::new();
    let mut add = |kind: K, entity_id: TopologyId, entity_kind: &'static str, related_entity_ids: Vec<TopologyId>, detail: &str| {
        out.push(TopoGeomFeature { kind, entity_id, entity_kind, related_entity_ids, detail: detail.into() });
    };
    // These are explicit source records, not inferred geometric features.
    let mut vertex_faces = BTreeMap::<TopologyId,BTreeSet<TopologyId>>::new();
    for edge in &brep.edges {
        for vertex in &edge.vertices {
            vertex_faces.entry(*vertex).or_default().extend(graph.edge_faces(edge.id).iter().copied());
        }
    }
    for vertex in &brep.vertices {
        let faces = vertex_faces.remove(&vertex.id).unwrap_or_default();
        add(K::Vertex, vertex.id, "Vertex", faces.into_iter().collect(), "CAD-IR source vertex");
    }
    for shell in &brep.shells { add(K::Shell, shell.id, "Shell", shell.faces.clone(), "CAD-IR source shell"); }
    for solid in &brep.solids {
        let faces = brep.shells.iter().filter(|shell|solid.shells.contains(&shell.id))
            .flat_map(|shell|shell.faces.iter().copied()).collect::<BTreeSet<_>>();
        add(K::Solid, solid.id, "Solid", faces.into_iter().collect(), "CAD-IR source solid");
    }
    for boundary in &brep.loops {
        let kind = if !boundary.is_closed { K::OpenLoop } else {
            match boundary.role {
                cad_ir::topology::WireRole::Outer => K::OuterLoop,
                cad_ir::topology::WireRole::Inner => K::InnerLoop,
                cad_ir::topology::WireRole::Unknown => continue,
            }
        };
        add(kind, boundary.id, "Loop", vec![boundary.face], "CAD-IR explicit loop role");
    }
    for wire in &brep.wires {
        let faces = brep.faces.iter().filter(|face|face.wires.contains(&wire.id))
            .map(|face|face.id).collect();
        add(if wire.is_closed {K::ClosedWire} else {K::OpenWire},wire.id,"Wire",faces,"CAD-IR explicit wire");
    }
    for (source, face) in brep.faces.iter().zip(&part.faces) {
        let kind = match &face.surface {
            Surface::Plane {..} => K::PlaneFace, Surface::Cylinder {..} => K::CylinderFace,
            Surface::Cone {..} => K::ConeFace, Surface::Sphere {..} => K::SphereFace,
            Surface::Torus {..} => K::TorusFace, Surface::Freeform {..} => K::BSplineFace,
            _ => K::OtherSurfaceFace,
        };
        add(kind, source.id, "Face", vec![], "Haecceity surface carrier");
    }
    for (source, edge) in brep.edges.iter().zip(&part.edges) {
        let kind = match &edge.curve {
            Curve::Line {..} => K::LineEdge, Curve::Circle {..} => K::CircleEdge,
            Curve::Ellipse {..} => K::EllipseEdge, Curve::Nurbs(_) => K::BSplineEdge,
            _ => K::OtherCurveEdge,
        };
        add(kind, source.id, "Edge", vec![], "Haecceity curve carrier");
        if let Some(incident) = graph.edges().get(&source.id) {
            let kind = match incident.topology {
                EdgeTopology::Boundary => Some(K::BoundaryEdge), EdgeTopology::Seam => Some(K::SeamEdge),
                EdgeTopology::Manifold => Some(K::ManifoldEdge), EdgeTopology::NonManifold => Some(K::NonManifoldEdge),
                _ => None,
            };
            if let Some(kind) = kind {
                add(kind, source.id, "Edge", incident.faces.clone(), "Source B-Rep incidence");
            }
        }
        if let Some(class) = adjacency.get(&source.id) {
            let kind = match class {
                EdgeAdjacencyKind::Convex => K::ConvexEdge, EdgeAdjacencyKind::Concave => K::ConcaveEdge,
                EdgeAdjacencyKind::Smooth => K::SmoothEdge, EdgeAdjacencyKind::Unknown => K::UnknownDihedralEdge,
            };
            add(kind, source.id, "Edge", vec![], "Haecceity arc classification");
        }
    }
    // Haecceity arc() classifies a face pair, not each shared edge. Preserve
    // that original result even where per-edge attribution must stay unknown.
    for (&(left, right), shared) in graph.pairs() {
        let (Some(i), Some(j)) = (graph.face_index(left), graph.face_index(right)) else {
            continue;
        };
        let kind = match part.arc(i, j) {
            Some(BrepArc::Convex) => K::ConvexFacePair,
            Some(BrepArc::Concave) => K::ConcaveFacePair,
            Some(BrepArc::Smooth) => K::SmoothFacePair,
            Some(BrepArc::Unknown) => K::UnknownDihedralFacePair,
            _ => continue, // No original adjacency record; do not synthesize one.
        };
        add(kind, left, "Face", vec![right],
            &format!("Haecceity face-pair arc; {} source shared edges", shared.len()));
    }
    for source in brep.edges.iter().skip(part.edges.len()) {
        // Explicit OCCT topology only; never publish it as an original
        // Haecceity curve or manufacturing-feature defining edge.
        add(K::OtherCurveEdge,source.id,"Edge",graph.edge_faces(source.id).to_vec(),
            "OCCT native-only degenerated pole edge; original singular boundary");
    }
    Ok(out)
}

/// A carrier supplied directly by Haecceity's public geometry measurement API.
/// In 0.7.3 axis() only admits resolved analytic cylinders, not cones or spheres.
#[derive(Clone, Copy)]
enum NativeRelationCarrier {
    Plane(quiddity::kernel::measure::Plane),
    Axis(quiddity::kernel::measure::Axis),
}

/// No locally chosen angular, distance or radius tolerance: the original
/// measure predicates are the same ones used by Quiddity datum candidates.
fn native_relation_kinds(
    a: NativeRelationCarrier, b: NativeRelationCarrier,
) -> [Option<crate::topology::topology_features::TopoGeomFeatureKind>; 3] {
    use crate::topology::topology_features::TopoGeomFeatureKind as K;
    use quiddity::kernel::measure;
    match (a,b) {
        (NativeRelationCarrier::Plane(a), NativeRelationCarrier::Plane(b)) => [
            measure::coplanar(&a,&b).then_some(K::CoplanarFaces),
            measure::parallel(a.normal,b.normal).then_some(K::ParallelFaces),
            measure::perpendicular(a.normal,b.normal).then_some(K::PerpendicularFaces),
        ],
        (NativeRelationCarrier::Axis(a), NativeRelationCarrier::Axis(b)) => [
            measure::same_axis(&a,&b).then_some(K::CoaxialFaces),
            measure::coaxial(&a,&b).then_some(K::SameDiameterCoaxialFaces),
            if measure::parallel(a.direction,b.direction) { Some(K::ParallelAxes) }
            else { measure::perpendicular(a.direction,b.direction).then_some(K::PerpendicularAxes) },
        ],
        (NativeRelationCarrier::Axis(a), NativeRelationCarrier::Plane(p))
        | (NativeRelationCarrier::Plane(p), NativeRelationCarrier::Axis(a)) => [
            measure::perpendicular(a.direction,p.normal).then_some(K::AxisParallelToPlane),
            measure::parallel(a.direction,p.normal).then_some(K::AxisNormalToPlane),
            None,
        ],
    }
}

/// The original API provides pair predicates, not an all-pairs result table.
/// Enumerate each unordered pair once, scoped to its native solid (unowned
/// faces form the separate open-topology scope). Do not materialize millions
/// of pair records on large models: leave entire over-budget scopes unexamined
/// and publish the precise coverage instead of reporting false zero results.
const NATIVE_RELATION_PAIR_BUDGET: usize = 250_000;

fn map_native_geometry_relations(
    brep: &BRepTopology, part: &Part, summary: &mut GeometryTopologySummary,
    pair_budget: usize,
) -> Result<Vec<crate::topology::topology_features::TopoGeomFeature>,String> {
    use crate::topology::topology_features::TopoGeomFeature;
    use quiddity::kernel::measure;
    crate::step_upstream::validate_ordered_domain(brep,part)?;
    let mut groups: BTreeMap<Option<usize>,Vec<(TopologyId,NativeRelationCarrier)>> = BTreeMap::new();
    for (index,face) in part.faces.iter().enumerate() {
        let carrier = measure::plane(part,index).map(NativeRelationCarrier::Plane)
            .or_else(|| measure::axis(part,index).map(NativeRelationCarrier::Axis));
        if let Some(carrier) = carrier {
            groups.entry(face.solid).or_default().push((brep.faces[index].id,carrier));
        }
    }
    summary.native_relations_evaluated=true;
    summary.native_relation_eligible_faces=groups.values().map(Vec::len).sum();
    summary.native_relation_candidate_pairs=0;
    summary.native_relation_checked_pairs=0;
    summary.native_relation_skipped_groups=0;
    summary.native_relation_count=0;
    let mut out=Vec::new();
    for faces in groups.values() {
        let pairs=faces.len().saturating_mul(faces.len().saturating_sub(1))/2;
        summary.native_relation_candidate_pairs=summary.native_relation_candidate_pairs.saturating_add(pairs);
        if pairs>pair_budget.saturating_sub(summary.native_relation_checked_pairs) {
            summary.native_relation_skipped_groups+=1;
            continue;
        }
        summary.native_relation_checked_pairs+=pairs;
        for (i,&(left,a)) in faces.iter().enumerate() {
            for &(right,b) in faces.iter().skip(i+1) {
                for kind in native_relation_kinds(a,b).into_iter().flatten() {
                    out.push(TopoGeomFeature {kind,entity_id:left,entity_kind:"Face",
                        related_entity_ids:vec![right],detail:"Haecceity measure 原版解析面关系（同一实体范围）".into()});
                }
            }
        }
    }
    summary.native_relation_count=out.len();
    Ok(out)
}

/// Update face-pair statistics from independently classified source edges.
pub fn apply_native_adjacencies(
    brep: &BRepTopology,
    summary: &mut GeometryTopologySummary,
    edges: &BTreeMap<TopologyId, EdgeAdjacencyKind>,
) {
    if let Ok(graph)=BrepAag::index(brep){apply_aag_adjacencies(&graph,summary,edges);}
}
pub fn apply_aag_adjacencies(graph:&BrepAag,summary:&mut GeometryTopologySummary,edges:&BTreeMap<TopologyId,EdgeAdjacencyKind>){
    let pairs=graph.pairs().values().map(|ids|{
        let mut kinds=ids.iter().map(|id|edges.get(id).copied().unwrap_or(EdgeAdjacencyKind::Unknown));
        let first=kinds.next().unwrap_or(EdgeAdjacencyKind::Unknown);
        if kinds.all(|k|k==first){first}else{EdgeAdjacencyKind::Unknown}
    });
    summary.convex_adjacencies=0; summary.concave_adjacencies=0;
    summary.smooth_adjacencies=0; summary.unknown_adjacencies=0;
    for kind in pairs {
        match kind {
            EdgeAdjacencyKind::Convex => summary.convex_adjacencies+=1,
            EdgeAdjacencyKind::Concave => summary.concave_adjacencies+=1,
            EdgeAdjacencyKind::Smooth => summary.smooth_adjacencies+=1,
            EdgeAdjacencyKind::Unknown => summary.unknown_adjacencies+=1,
        }
    }
}

/// Run Quiddity on one CAD-IR B-Rep definition. The caller must supply a verified
/// conversion from the definition's native length unit to millimetres.
pub fn recognize_brep(
    brep: &BRepTopology,
    unit_scale_to_mm: f64,
) -> Result<BRepRecognition, String> {
    recognize_brep_with_adjacencies(brep, unit_scale_to_mm, None)
}

/// Native adjacency is independent of Quiddity's conversion and remains available
/// when machining recognition cannot construct its legacy Part.
pub fn recognize_brep_with_adjacencies(
    brep: &BRepTopology,
    unit_scale_to_mm: f64,
    native: Option<&BTreeMap<TopologyId, EdgeAdjacencyKind>>,
) -> Result<BRepRecognition, String> {
    let graph=BrepAag::build(brep)?;
    recognize_brep_with_aag(brep,&graph,unit_scale_to_mm,native)
}
pub fn recognize_brep_with_aag(brep:&BRepTopology,graph:&BrepAag,unit_scale_to_mm:f64,
    native:Option<&BTreeMap<TopologyId,EdgeAdjacencyKind>>)->Result<BRepRecognition,String>{
    recognize_brep_with_frames(brep,graph,unit_scale_to_mm,native,&BRepParameterFrames::default())
}

/// Shared source-exact parameter metadata for recognition and projection.
pub(crate) fn recognize_brep_with_frames(brep:&BRepTopology,graph:&BrepAag,unit_scale_to_mm:f64,
    native:Option<&BTreeMap<TopologyId,EdgeAdjacencyKind>>,frames:&BRepParameterFrames)->Result<BRepRecognition,String>{
    if !unit_scale_to_mm.is_finite() || unit_scale_to_mm <= 0.0 {
        return Err("源长度单位未知或无效，拒绝按猜测单位执行 B-Rep 特征识别".into());
    }
    let topology = summarize_aag_topology(brep,graph);
    let _ = native; // Compatibility argument; only Haecceity classes are authoritative.
    let built = match build_haecceity_part_with_frames(brep, unit_scale_to_mm, frames) {
        Ok(built) => built,
        Err(error) => {
            return Ok(BRepRecognition {
                topo_features: Vec::new(),
                features: Vec::new(),
                supporting_evidence: Vec::new(),
                topology,
                diagnostics: vec![format!(
                    "几何/拓扑分析已完成；Quiddity B-Rep 转换不完整，已跳过加工特征识别：{error}"
                )],
                face_count: brep.faces.len(),
                candidate_count: 0,
                rejected_candidate_count: 0,
                recognizer_failure_count: 1,
                original_inventory_parity: None,
            native_recognition_document: None,
            native_supplemental_parity: None,
                edge_adjacencies: BTreeMap::new(),
            });
        }
    };
    recognize_mapped_part(brep,graph,&built.part,unit_scale_to_mm,built.diagnostics)
}

/// Native STEP Part, already independently mapped to CAD-IR Face/Edge IDs.
pub(crate) fn recognize_mapped_part(brep:&BRepTopology,graph:&BrepAag,part:&Part,
    unit_scale_to_mm:f64,diagnostics:Vec<String>)->Result<BRepRecognition,String>{
    crate::step_upstream::validate_ordered_domain(brep,part)?;
    let mut topology=summarize_aag_topology(brep,graph);
    let edge_adjacencies = classify_brep_adjacencies_from_part(graph, part);
    let mut topo_features = map_part_topology(brep, graph, part, &edge_adjacencies)?;
    topo_features.extend(map_native_geometry_relations(brep,part,&mut topology,NATIVE_RELATION_PAIR_BUDGET)?);
    let mut diagnostics=diagnostics;
    if topology.native_relation_skipped_groups>0 {
        diagnostics.push(format!("Haecceity 几何关系检查 {}/{} 面对；{} 个实体范围超出上限未检查，不代表没有关系。",topology.native_relation_checked_pairs,topology.native_relation_candidate_pairs,topology.native_relation_skipped_groups));
    }
    apply_aag_adjacencies(graph,&mut topology,&edge_adjacencies);
    if part.solids.is_empty() {
        diagnostics.push("该 B-Rep 没有闭合实体，仅完成几何/拓扑分析；本阶段暂不对开放 Shell/Sheet Body 执行加工特征识别。".into());
        return Ok(BRepRecognition {
            topo_features,
            features: Vec::new(),
            supporting_evidence: Vec::new(),
            topology,
            diagnostics,
            face_count: brep.faces.len(),
            candidate_count: 0,
            rejected_candidate_count: 0,
            recognizer_failure_count: 0,
            original_inventory_parity: None,
            native_recognition_document: None,
            native_supplemental_parity: None,
            edge_adjacencies,
        });
    }
    let mut result = match recognize_part(part, Some(brep), Some(graph), unit_scale_to_mm, diagnostics) {
        Ok(result) => result,
        Err(error) => BRepRecognition { recognizer_failure_count: 1, diagnostics: vec![error], face_count: brep.faces.len(), ..Default::default() },
    };
    result.topo_features = topo_features;
    crate::topology::topology_features::append_verified_transitions(&mut result.topo_features, &result.features);
    result.topology = topology;
    result.edge_adjacencies = edge_adjacencies;
    Ok(result)
}

/// Direct STEP fallback for the application's native STEP-open route. Haecceity
/// reads exact STEP B-Rep and normalises its declared length unit to millimetres.
#[allow(dead_code)] // Retained compatibility or diagnostic interface.
pub fn recognize_step_file(path: &Path) -> Result<BRepRecognition, String> {
    let part = quiddity::kernel::read_step_file(path)
        .map_err(|error| format!("STEP B-Rep 读取失败：{error}"))?;
    let topology = summarize_part_topology(&part);
    if part.solids.is_empty() {
        return Ok(BRepRecognition {
            topo_features: Vec::new(),
            features: Vec::new(),
            supporting_evidence: Vec::new(),
            topology,
            diagnostics: vec!["STEP B-Rep 没有闭合 Solid；仅完成几何/拓扑分析，跳过加工特征识别。".into()],
            face_count: part.faces.len(),
            candidate_count: 0,
            rejected_candidate_count: 0,
            recognizer_failure_count: 0,
            original_inventory_parity: None,
            native_recognition_document: None,
            native_supplemental_parity: None,
            edge_adjacencies: BTreeMap::new(),
        });
    }
    let mut result = recognize_part(&part, None, None, 1.0, Vec::new())?;
    result.topology = topology;
    Ok(result)
}

fn recognize_part(
    part: &Part,
    source_brep: Option<&BRepTopology>,
    source_graph: Option<&BrepAag>,
    unit_scale_to_mm: f64,
    mut diagnostics: Vec<String>,
) -> Result<BRepRecognition, String> {
    let evidence = quiddity::evidence_with(
        part,
        false,
        &quiddity::RecognitionOptions::default(),
    )
    .map_err(|error| format!("Quiddity B-Rep 识别失败：{error}"))?;
    // Match Draftwright's native bridge: an incomplete run is not a complete feature
    // inventory. Do not publish a plausible-looking subset as authoritative.
    if evidence.complete == Some(false) || !evidence.failures.is_empty() {
        let failures = evidence.failures.iter().take(8).map(|failure| format!(
            "{} / {}：{}{}",
            failure.family,
            failure.stage,
            failure.message.as_deref().unwrap_or("未提供原因"),
            if failure.blocked_by.is_empty() {
                String::new()
            } else {
                format!("（依赖失败：{}）", failure.blocked_by.join(", "))
            },
        )).collect::<Vec<_>>().join("；");
        return Err(format!(
            "Quiddity 识别未完整完成（complete={:?}，失败记录={}）；按 Draftwright 的 fail-closed 规则拒绝发布部分加工特征。{}",
            evidence.complete,
            evidence.failures.len(),
            failures,
        ));
    }
    if evidence.schema_version != "quiddity-rust/evidence/1" || evidence.coordinate_space != "file" {
        return Err(format!(
            "不支持的 Quiddity Evidence 契约：schema={} coordinate_space={}；当前只接受 quiddity-rust/evidence/1 的 file 坐标。",
            evidence.schema_version, evidence.coordinate_space,
        ));
    }
    if evidence.face_count != part.faces.len()
        || evidence.face_sources.len() != part.faces.len()
        || evidence.edge_sources.len() != part.edges.len()
    {
        return Err(format!(
            "Quiddity Evidence 拓扑数量不一致：Face={} / Part Face={} / FaceSource={}；EdgeSource={} / Part Edge={}，拒绝映射特征 ID。",
            evidence.face_count, part.faces.len(), evidence.face_sources.len(),
            evidence.edge_sources.len(), part.edges.len(),
        ));
    }
    // A STEP source identifier is (entity, placed instance), not just an arena index.
    // Compare the actual engine evidence to the same original Part before mapping.
    for (index, source) in evidence.face_sources.iter().enumerate() {
        if source.as_ref().map(|s| (s.entity, s.instance))
            != part.face_source(index).map(|s| (s.entity, s.instance)) {
            return Err(format!("Quiddity FaceSource identity mismatch at index {index}"));
        }
    }
    for (index, source) in evidence.edge_sources.iter().enumerate() {
        if source.as_ref().map(|s| (s.entity, s.instance))
            != part.edge_source(index).map(|s| (s.entity, s.instance)) {
            return Err(format!("Quiddity EdgeSource identity mismatch at index {index}"));
        }
    }
    if let Some(brep) = source_brep {
        crate::step_upstream::validate_ordered_domain(brep,part)?;
    }
    let face_ids = source_brep.map(|brep| brep.faces.iter().map(|face| face.id).collect::<Vec<_>>());
    let mut result = BRepRecognition {
        topo_features: Vec::new(),
        features: Vec::new(),
        supporting_evidence: Vec::new(),
        topology: GeometryTopologySummary::default(),
        diagnostics: std::mem::take(&mut diagnostics),
        face_count: evidence.face_count,
        candidate_count: evidence.candidates.len(),
        rejected_candidate_count: evidence.rejected_candidates.len(),
        recognizer_failure_count: evidence.failures.len(),
        original_inventory_parity: None,
            native_recognition_document: None,
            native_supplemental_parity: None,
        edge_adjacencies: BTreeMap::new(),
    };

    let edge_ids = source_brep.map(|brep| brep.edges.iter().take(part.edges.len()).map(|edge| edge.id).collect::<Vec<_>>());
    let mut evidence_to_result = HashMap::<usize, usize>::new();
    let mut pending_members = Vec::<(usize, Vec<usize>, FeatureRelationKind)>::new();
    for (evidence_index, record) in evidence.features.iter().enumerate() {
        match quiddity_record_role(record.family, &record.record) {
            QuiddityRecordRole::SupportingEvidence => {
                let defining_face_indices = record.defining_faces.clone();
                let constituent_face_indices = record.constituent_faces.clone();
                let host_face_indices = record.host_faces.clone();
                let instance_face_group_indices = record.instance_faces.clone();
                if let Err(error) = validate_feature_face_indices(
                    &defining_face_indices,
                    &constituent_face_indices,
                    &host_face_indices,
                    &instance_face_group_indices,
                    evidence.face_count,
                ) {
                    return Err(format!("Quiddity supporting evidence {}[{}]: {error}",record.family,record.index));
                }
                let (defining_faces, constituent_faces, host_faces, instance_face_groups) =
                    if let Some(ids) = face_ids.as_deref() {
                        let mapped = (
                            map_face_indices(&defining_face_indices, ids),
                            map_face_indices(&constituent_face_indices, ids),
                            map_face_indices(&host_face_indices, ids),
                            map_face_groups(&instance_face_group_indices, ids),
                        );
                        match mapped {
                            (Ok(defining), Ok(constituent), Ok(host), Ok(groups)) =>
                                (defining, constituent, host, groups),
                            (a, b, c, d) => {
                                let error = [a.err(), b.err(), c.err(), d.err()]
                                    .into_iter().flatten().next()
                                    .unwrap_or_else(|| "未知 Face 映射错误".into());
                                return Err(format!("Quiddity supporting evidence {}[{}] Face mapping: {error}",record.family,record.index));
                            }
                        }
                    } else {
                        (Vec::new(), Vec::new(), Vec::new(), Vec::new())
                    };
                result.supporting_evidence.push(SupportingEvidenceRecord {
                    evidence_index,
                    family_record_index: record.index,
                    family: record.family.to_string(),
                    record: record.record.clone(),
                    defining_face_indices,
                    constituent_face_indices,
                    host_face_indices,
                    instance_face_group_indices,
                    defining_faces,
                    constituent_faces,
                    host_faces,
                    instance_face_groups,
                });
                continue;
            }
            QuiddityRecordRole::Refusal => {
                let reason = record.record.get("reason")
                    .or_else(|| record.record.get("refused"))
                    .and_then(Value::as_str).unwrap_or("Quiddity 拒绝记录");
                result.diagnostics.push(format!(
                    "Quiddity 拒绝记录 {}[{}]：{}；不作为已识别加工特征。",
                    record.family, record.index, reason,
                ));
                continue;
            }
            QuiddityRecordRole::Unknown => {
                return Err(format!(
                    "Quiddity Evidence 返回未登记 family '{}'（记录 {}）；为避免静默漏识别或错误分类，拒绝发布本次加工特征清单。",
                    record.family, record.index,
                ));
            }
            QuiddityRecordRole::Feature => {}
        }
        let defining_face_indices = record.defining_faces.clone();
        let constituent_face_indices = record.constituent_faces.clone();
        let host_face_indices = record.host_faces.clone();
        let instance_face_group_indices = record.instance_faces.clone();
        if let Err(error) = validate_feature_face_indices(
            &defining_face_indices,
            &constituent_face_indices,
            &host_face_indices,
            &instance_face_group_indices,
            evidence.face_count,
        ) {
            return Err(format!("Quiddity {}[{}] Face evidence: {error}",record.family,record.index));
        }
        let (defining_faces, constituent_faces, host_faces, instance_face_groups) =
            if let Some(ids) = face_ids.as_deref() {
                let mapped = (
                    map_face_indices(&defining_face_indices, ids),
                    map_face_indices(&constituent_face_indices, ids),
                    map_face_indices(&host_face_indices, ids),
                    map_face_groups(&instance_face_group_indices, ids),
                );
                match mapped {
                    (Ok(defining), Ok(constituent), Ok(host), Ok(groups)) =>
                        (defining, constituent, host, groups),
                    (a, b, c, d) => {
                        let error = [a.err(), b.err(), c.err(), d.err()]
                            .into_iter().flatten().next()
                            .unwrap_or_else(|| "未知 Face 映射错误".into());
                        return Err(format!("Quiddity {}[{}] Face mapping: {error}",record.family,record.index));
                    }
                }
            } else {
                (Vec::new(), Vec::new(), Vec::new(), Vec::new())
            };
        let defining_edge_indices = parse_edge_indices(&record.record)
            .and_then(|indices| {
                validate_topology_indices(&indices, part.edges.len(), "Edge")?;
                Ok(indices)
            }).map_err(|error| format!("Quiddity {}[{}] Edge evidence: {error}", record.family, record.index))?;
        let defining_edges = if let Some(ids) = edge_ids.as_deref() {
            map_edge_indices(&defining_edge_indices, ids)?
        } else {
            Vec::new()
        };
        let feature_face_indices = defining_face_indices.iter()
            .chain(constituent_face_indices.iter()).copied().collect::<Vec<_>>();
        let geometry_tolerance_mm = feature_geometry_tolerance_mm(
            source_brep,
            &feature_face_indices,
            &defining_edge_indices,
            unit_scale_to_mm,
        );
        let treatment_faces = defining_faces.iter()
            .chain(constituent_faces.iter()).copied().collect::<BTreeSet<_>>();
        let is_transition = matches!(
            record.family,
            "fillets" | "blends" | "fillet_chains" | "fillet_groups"
                | "chamfers" | "oriented_chamfers" | "internal_bevels"
        );
        let boundary_chains = if is_transition {
            source_brep.zip(source_graph).map(|(brep,graph)| transition_boundary_chains_with_aag(brep,graph,&treatment_faces))
                .unwrap_or_default()
        } else {
            Vec::new()
        };
        let boundary_edges = boundary_chains.iter()
            .flat_map(|chain| chain.edge_ids.iter().copied())
            .collect::<BTreeSet<_>>().into_iter().collect();
        let result_index = result.features.len();
        evidence_to_result.insert(evidence_index, result_index);
        if !record.members.is_empty() {
            if let Some(kind) = member_relation_kind(record.family) {
                pending_members.push((result_index, record.members.clone(), kind));
            } else {
                return Err(format!(
                    "Quiddity {}[{}] 含成员索引，但该 family 尚无明确组合关系类型；拒绝发布缺少成员的组合记录。",
                    record.family, record.index,
                ));
            }
        }
        result.features.push(RecognizedFeature {
            evidence_index,
            native_recognition_id: None,
            native_recognition_member_ids: Vec::new(),
            family_record_index: record.index,
            family: record.family.to_string(),
            category: FeatureCategory::from_family(record.family),
            parameters: record.record.clone(),
            defining_face_indices,
            constituent_face_indices,
            host_face_indices,
            instance_face_group_indices,
            defining_faces,
            constituent_faces,
            host_faces,
            instance_face_groups,
            defining_edge_indices,
            defining_edges,
            geometry_tolerance_mm,
            boundary_edges,
            boundary_chains,
            native_member_evidence_indices: record.members.clone(),
            relations: Vec::new(),
        });
    }
    for (result_index, evidence_members, kind) in pending_members {
        let related = match resolve_evidence_members(
            &evidence_members,
            evidence.features.len(),
            &evidence_to_result,
            result_index,
        ) {
            Ok(related) => related,
            Err(error) => {
                return Err(format!("Quiddity {} member mapping: {error}",result.features[result_index].family));
            }
        };
        let family = result.features[result_index].family.clone();
        let detail = match kind {
            FeatureRelationKind::PatternMember =>
                format!("{family} 的成员关系来自 Quiddity 已接受的阵列证据。"),
            FeatureRelationKind::FilletChainMember =>
                "该圆角链由 Quiddity 明确接受的圆角面组成。".into(),
            FeatureRelationKind::FilletGroupMember =>
                "该圆角组由 Quiddity 明确接受的圆角链组成。".into(),
            _ => "该组合成员关系来自 Quiddity 已接受的证据。".into(),
        };
        result.features[result_index].relations.push(FeatureRelation {
            kind,
            related_feature_indices: related.clone(),
            detail,
        });
        for member in related {
            result.features[member].relations.push(FeatureRelation {
                kind,
                related_feature_indices: vec![result_index],
                detail: match kind {
                    FeatureRelationKind::PatternMember =>
                        format!("该特征属于 Quiddity 已接受的 {family} 阵列。"),
                    FeatureRelationKind::FilletChainMember =>
                        "该圆角面属于 Quiddity 已接受的圆角链。".into(),
                    FeatureRelationKind::FilletGroupMember =>
                        "该圆角链属于 Quiddity 已接受的圆角组。".into(),
                    _ => "该特征属于 Quiddity 已接受的组合。".into(),
                },
            });
        }
    }
    // Do not infer additional feature relationships beyond Quiddity member records.

    if !evidence.rejected_candidates.is_empty() {
        result.diagnostics.push(format!(
            "Quiddity 拒绝了 {} 个候选特征；这些候选不会计入识别结果。",
            evidence.rejected_candidates.len()
        ));
        for candidate_index in evidence.rejected_candidates.iter().take(16) {
            if let Some(candidate) = evidence.candidates.get(*candidate_index) {
                result.diagnostics.push(format!(
                    "拒绝候选 {}[{}]：{}。",
                    candidate.family, candidate.index, candidate.reason_value(),
                ));
            } else {
                result.diagnostics.push(format!(
                    "Quiddity rejected_candidates 引用了越界候选索引 {candidate_index}。",
                ));
            }
        }
        if evidence.rejected_candidates.len() > 16 {
            result.diagnostics.push(format!(
                "另有 {} 个拒绝候选的逐项原因未展开。",
                evidence.rejected_candidates.len() - 16,
            ));
        }
    }
    if let Some(complete) = evidence.complete {
        if !complete {
            result.diagnostics.push("Quiddity 报告本次识别未完整完成，请检查识别器失败记录。".into());
        }
    }
    if !evidence.failures.is_empty() {
        result.diagnostics.push(format!(
            "{} 个 Quiddity 识别器发生局部失败；已保留其他成功 family 的结果。",
            evidence.failures.len(),
        ));
        for failure in &evidence.failures {
            result.diagnostics.push(format!(
                "识别器失败：family={} stage={} message={} blocked_by={}",
                failure.family,
                failure.stage,
                failure.message.as_deref().unwrap_or("未提供"),
                if failure.blocked_by.is_empty() { "无".to_string() } else { failure.blocked_by.join(", ") },
            ));
        }
    }
    // Audit the entire original inventory, including supporting records. A
    // locally dropped accepted record must never look like an engine success.
    verify_evidence_inventory(&evidence, &result, source_brep)?;
    result.original_inventory_parity = Some(inventory_parity_summary(&evidence, &result));
    if let Some(brep) = source_brep {
        append_full_native_recognition(part, brep, unit_scale_to_mm, evidence.features.len(), &mut result);
        if result.native_supplemental_parity.as_ref().and_then(|r| r.get("complete")).and_then(Value::as_bool) != Some(true) {
            result.recognizer_failure_count += 1;
            result.diagnostics.push("Quiddity recognition/6 补充结果未完整映射；仅保留已验证的原版特征，不标记为完整识别。".into());
        }
    }
    if result.features.is_empty() {
        result.diagnostics.push("没有发现通过证据验证的加工特征。".into());
    }
    Ok(result)
}

/// Per-family counts are taken independently from the native evidence and the
/// published adapter inventory. The exact parameter/face/edge comparison has
/// already passed verify_evidence_inventory before this report is constructed.
fn inventory_parity_summary(
    original: &quiddity::evidence_view::EvidenceDocument,
    mapped: &BRepRecognition,
) -> Value {
    // Columns: original accepted, mapped accepted, original support, mapped
    // support, original refusal. Refusals must not count as machining features.
    let mut counts: BTreeMap<&str, [usize; 5]> = BTreeMap::new();
    for record in &original.features {
        let column = match quiddity_record_role(record.family, &record.record) {
            QuiddityRecordRole::Feature => 0,
            QuiddityRecordRole::SupportingEvidence => 2,
            QuiddityRecordRole::Refusal => 4,
            QuiddityRecordRole::Unknown => continue, // rejected by preceding audit
        };
        counts.entry(record.family).or_default()[column] += 1;
    }
    for record in &mapped.features {
        counts.entry(record.family.as_str()).or_default()[1] += 1;
    }
    for record in &mapped.supporting_evidence {
        counts.entry(record.family.as_str()).or_default()[3] += 1;
    }
    let families: BTreeMap<_, _> = counts.into_iter().map(|(family, c)| (family,
        serde_json::json!({"original_accepted":c[0], "mapped_accepted":c[1],
            "original_support":c[2], "mapped_support":c[3], "original_refusals":c[4]})))
        .collect();
    serde_json::json!({"original_schema": original.schema_version,
        "coordinate_space": original.coordinate_space, "families": families,
        "exact_record_parameters_and_face_edge_indices_verified": true,
        "exact_member_links_verified": true,
        "original_recognizer_failure_count":original.failures.len(),
        "original_candidate_count": original.candidates.len(),
        "original_rejected_candidate_count": original.rejected_candidates.len()})
}

/// These recognition/6 families are not published as accepted features by
/// evidence/1 in the pinned 0.7.3 API. Recess source aliases are intentionally
/// not duplicated: evidence/1 consolidates them into section_recesses.
const FULL_NATIVE_ONLY_FAMILIES: &[&str] = &[
    "cylindrical_profiles", "annular_grooves", "face_grooves", "round_grooves",
    "tapers", "v_grooves", "semicircular_blind_slots", "v_channels",
    "rectangular_through_notches", "prismatic_through_cuts",
    "gusset_rib_patterns", "slot_patterns", "pocket_patterns", "section_recess_patterns",
];

#[cfg(test)]
#[test]
fn full_native_catalog_mapped_from_pinned_original_publication() {
    use quiddity::evidence_view::PHYSICAL_FAMILIES;
    let menu: BTreeSet<&str> = MACHINING_MENU_GROUPS.iter()
        .flat_map(|(_,selectors)| selectors.iter().copied()).collect();
    for &family in FULL_NATIVE_ONLY_FAMILIES {
        assert!(quiddity::recognition::record_types(family).is_some(), "not a recognition/6 family: {family}");
        assert!(!PHYSICAL_FAMILIES.contains(&family), "duplicate evidence family: {family}");
        assert!(menu.contains(family), "missing UI mapping: {family}");
        assert_eq!(quiddity_record_role(family,&serde_json::json!({})),QuiddityRecordRole::Feature);
    }
}

fn load_full_native_document(part: &Part) -> Result<quiddity::recognition::RecognitionDocument, String> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let recognition = quiddity::recognise_with(part, &quiddity::RecognitionOptions::default());
        quiddity::recognition::document(&recognition, part.faces.len())
    })).map_err(|_| "original recognition/6 document panicked".to_string())
}

fn complete_native_document(doc: &quiddity::recognition::RecognitionDocument, face_count: usize) -> bool {
    doc.complete != Some(false) && doc.failures.is_empty()
        && doc.schema_version == "quiddity-rust/recognition/6"
        && doc.coordinate_space == "file" && doc.face_count == face_count
}

fn append_full_native_recognition(
    part: &Part, brep: &BRepTopology, scale: f64, evidence_len: usize, mapped: &mut BRepRecognition,
) {
    let document = match load_full_native_document(part) {
        Ok(doc) => doc,
        Err(reason) => {
            mapped.diagnostics.push(format!("Quiddity 完整识别接口不可用：{reason}"));
            mapped.native_supplemental_parity = Some(serde_json::json!({"complete":false,"error":reason}));
            return;
        }
    };
    if !complete_native_document(&document, part.faces.len()) {
        mapped.diagnostics.push("Quiddity recognition/6 不完整或契约不符，未发布补充特征。".into());
        mapped.native_supplemental_parity = Some(serde_json::json!({"complete":false,"error":"native document incomplete or incompatible"}));
    } else {
        let report = append_verified_native_records(&document.records, brep, part.edges.len(), scale, evidence_len, mapped);
        mapped.native_supplemental_parity = Some(report);
    }
    mapped.native_recognition_document = Some(document);
}

fn exact_face_indices(a: &[usize], b: &[usize]) -> bool {
    let mut left = a.to_vec(); left.sort_unstable();
    let mut right = b.to_vec(); right.sort_unstable();
    left == right
}

/// Resolve an original recognition/6 member to one existing published feature.
/// The only aliases here are the upstream publication's explicit merges of
/// oriented slots/chamfers. Never guess a member from position or geometry.
fn native_member_result_index(
    member: &quiddity::recognition::Record, features: &[RecognizedFeature],
) -> Result<usize, String> {
    use quiddity::features::evidence::EvidenceStatus;
    if member.is_refusal() || member.evidence_status != EvidenceStatus::Verified || member.faces.is_empty() {
        return Err(format!("member {} is not a verified native occurrence", member.id));
    }
    let mut matching = features.iter().enumerate().filter(|(_, f)| {
        let same_family = f.family == member.family
            || (member.family == "slots" && f.family == "oriented_slots")
            || (member.family == "chamfers" && f.family == "oriented_chamfers");
        same_family && exact_face_indices(&member.faces, &f.defining_face_indices)
            && exact_face_indices(&member.constituent_faces, &f.constituent_face_indices)
            && f.native_recognition_id.as_ref().is_none_or(|id| id == &member.id)
    }).map(|(i,_)| i);
    let first = matching.next().ok_or_else(|| format!("member {} has no exact mapped feature", member.id))?;
    if matching.next().is_some() {
        return Err(format!("member {} has ambiguous mapped identity", member.id));
    }
    Ok(first)
}

/// Validate the exact published membership contract, including the count of
/// embedded members. A missing GUI feature row is not missing native evidence.
fn native_pattern_member_contract(record: &quiddity::recognition::Record) -> Result<&'static str,String> {
    let (field, family) = match record.family.as_str() {
        "gusset_rib_patterns" => ("ribs","gusset_ribs"),
        "slot_patterns" => ("slots","slots"),
        "pocket_patterns" => ("pockets","pockets"),
        "section_recess_patterns" => ("members","section_recesses"),
        _ => return Err("unknown native derived-member contract".into()),
    };
    let published=record.parameters.get(field).and_then(Value::as_array)
        .ok_or("native pattern member payload is missing")?;
    if record.members.is_empty() || published.len()!=record.members.len() {
        return Err("native pattern member count differs from published payload".into());
    }
    if family=="section_recesses" {
        for (ordinal,id) in published.iter().zip(&record.members) {
            let index=ordinal.as_u64().ok_or("invalid original section recess ordinal")?;
            if id!=&format!("section_recesses/{index}") {
                return Err("native section recess member ordinal differs from record ID".into());
            }
        }
    }
    Ok(family)
}

fn append_verified_native_records(
    records: &[quiddity::recognition::Record], brep: &BRepTopology, native_edge_count: usize,
    scale: f64, evidence_len: usize, mapped: &mut BRepRecognition,
) -> Value {
    use quiddity::features::evidence::EvidenceStatus;
    let face_ids: Vec<_> = brep.faces.iter().map(|f| f.id).collect();
    let edge_ids: Vec<_> = brep.edges.iter().take(native_edge_count).map(|e| e.id).collect();
    let by_id: BTreeMap<_,_> = records.iter().map(|r| (r.id.as_str(), r)).collect();
    if by_id.len() != records.len() || edge_ids.len() != native_edge_count {
        return serde_json::json!({"complete":false,"error":"duplicate native record ID or incompatible edge domain"});
    }
    let evidence_families: BTreeSet<_> = mapped.features.iter().map(|f| f.family.clone()).collect();
    let mut counts: BTreeMap<String,[usize;4]> = BTreeMap::new();
    let mut rejected = Vec::new();
    let mut unlinked_members = Vec::new();
    // Independent records first, then derived records. A failed member lookup
    // refuses only that supplemental record, without mutating accepted results.
    for derived in [false, true] {
        for (ordinal, r) in records.iter().enumerate() {
            if !FULL_NATIVE_ONLY_FAMILIES.contains(&r.family.as_str())
                || member_relation_kind(&r.family).is_some() != derived { continue; }
            let row = counts.entry(r.family.clone()).or_default();
            if r.is_refusal() || r.evidence_status != EvidenceStatus::Verified {
                row[2] += 1; continue;
            }
            row[0] += 1;
            let build = (|| -> Result<(RecognizedFeature,Vec<usize>,Vec<Value>),String> {
                if evidence_families.contains(&r.family) {
                    return Err("family already published by evidence/1; refused duplicate namespace".into());
                }
                if r.faces.is_empty() || !r.faces.iter().all(|f| r.constituent_faces.contains(f)) {
                    return Err("native defining faces missing from constituent set".into());
                }
                let prefix = format!("{}/",r.family);
                let family_record_index = r.id.strip_prefix(prefix.as_str())
                    .and_then(|index| index.parse::<usize>().ok()).ok_or("invalid native record ID")?;
                let mut links = Vec::<(String,Option<usize>)>::new();
                let mut unlinked = Vec::new();
                let mut groups = Vec::new();
                let mut seen_member_ids = BTreeSet::new();
                let base_family = if derived { Some(native_pattern_member_contract(r)?) } else { None };
                if !derived && !r.members.is_empty() { return Err("unmapped native member relation".into()); }
                for id in &r.members {
                    if !seen_member_ids.insert(id.as_str()) { return Err("duplicate native member ID".into()); }
                    let member = by_id.get(id.as_str()).ok_or("native member ID absent from document")?;
                    if base_family!=Some(member.family.as_str()) || member.is_refusal()
                        || member.evidence_status!=EvidenceStatus::Verified || member.faces.is_empty()
                        || !member.faces.iter().all(|face| member.constituent_faces.contains(face)) {
                        return Err("native member is unverified, wrong family, or has invalid defining faces".into());
                    }
                    if !member.constituent_faces.iter().all(|face| r.constituent_faces.contains(face)) {
                        return Err("native member constituent faces outside the owner record".into());
                    }
                    // The native member is present and valid regardless of whether
                    // Evidence has a separate feature row (e.g. a pocket consolidated
                    // in section_recesses). Keep every original group, never guess a link.
                    let link=match native_member_result_index(member,&mapped.features) {
                        Ok(index)=>Some(index),
                        Err(reason)=>{
                            unlinked.push(serde_json::json!({"pattern":r.id,"member":id,"reason":reason}));
                            None
                        }
                    };
                    links.push((id.clone(),link));
                    groups.push(member.constituent_faces.clone());
                }
                let mut link_counts=BTreeMap::<usize,usize>::new();
                for (_,link) in &links { if let Some(i)=link { *link_counts.entry(*i).or_default()+=1; } }
                let members:Vec<usize>=links.into_iter().filter_map(|(id,link)| {
                    let index=link?;
                    if link_counts[&index]!=1 {
                        unlinked.push(serde_json::json!({"pattern":r.id,"member":id,"reason":"multiple native members share one UI row"}));
                        None
                    } else { Some(index) }
                }).collect();
                validate_feature_face_indices(&r.faces,&r.constituent_faces,&[],&groups,face_ids.len())?;
                let parameters = Value::Object(r.parameters.clone());
                let defining_edge_indices = parse_edge_indices(&parameters)?;
                let defining_edges = map_edge_indices(&defining_edge_indices,&edge_ids)?;
                let record = RecognizedFeature {
                    evidence_index: evidence_len.checked_add(ordinal).ok_or("native adapter index overflow")?,
                    native_recognition_id: Some(r.id.clone()),
                    native_recognition_member_ids: r.members.clone(),
                    family_record_index, family:r.family.clone(), category:FeatureCategory::from_family(&r.family),
                    parameters, defining_face_indices:r.faces.clone(), constituent_face_indices:r.constituent_faces.clone(),
                    host_face_indices:Vec::new(), instance_face_group_indices:groups.clone(),
                    defining_faces:map_face_indices(&r.faces,&face_ids)?,
                    constituent_faces:map_face_indices(&r.constituent_faces,&face_ids)?,
                    host_faces:Vec::new(), instance_face_groups:map_face_groups(&groups,&face_ids)?,
                    geometry_tolerance_mm:feature_geometry_tolerance_mm(Some(brep),&r.constituent_faces,&defining_edge_indices,scale),
                    defining_edge_indices, defining_edges, boundary_edges:Vec::new(), boundary_chains:Vec::new(),
                    native_member_evidence_indices:Vec::new(), relations:Vec::new(),
                };
                Ok((record,members,unlinked))
            })();
            match build {
                Ok((mut feature, members, unlinked)) => {
                    unlinked_members.extend(unlinked);
                    if let Some(kind) = member_relation_kind(&r.family) {
                        let owner = mapped.features.len();
                        if !members.is_empty() {
                            feature.relations.push(FeatureRelation {kind,related_feature_indices:members.clone(),
                                detail:format!("Quiddity 原版 {} 个成员；{} 个具独立界面定位入口。",r.members.len(),members.len())});
                        }
                        for member in members {
                            mapped.features[member].relations.push(FeatureRelation {kind,related_feature_indices:vec![owner],
                                detail:format!("属于 Quiddity 原版 {}",r.id)});
                        }
                    }
                    mapped.features.push(feature);
                    row[1] += 1;
                }
                Err(reason) => {
                    row[3] += 1;
                    rejected.push(serde_json::json!({"id":r.id,"family":r.family,"reason":reason}));
                    mapped.diagnostics.push(format!("Quiddity recognition/6 {} 未发布：{reason}",r.id));
                }
            }
        }
    }
    let families: BTreeMap<_,_> = counts.into_iter().map(|(family,c)| (family,serde_json::json!({
        "native_verified":c[0],"published":c[1],"native_unproved_or_refused":c[2],"adapter_refused":c[3]
    }))).collect();
    serde_json::json!({"complete":rejected.is_empty(),"source_schema":"quiddity-rust/recognition/6",
        "families":families,"rejected":rejected,"unlinked_ui_members":unlinked_members})
}

/// Independent full native recognition reference for headless evaluation.
/// The production EvidenceDocument adapter is deliberately unchanged here:
/// recognition/6 and evidence/1 are different publication contracts.
pub fn native_recognition_reference(part: &Part, mapped: &BRepRecognition) -> Value {
    let Some(native) = mapped.native_recognition_document.as_ref() else {
        return serde_json::json!({"complete":false,"error":"original recognition/6 document unavailable from this run"});
    };
    let complete = complete_native_document(native, part.faces.len());
    let comparison = if complete && mapped.original_inventory_parity.is_some() {
        Some(compare_native_reference_records(&native.records, &mapped.features))
    } else { None };
    serde_json::json!({"complete":complete,"comparison":comparison,
        "reference_document":native,
        "scope":"native recognition/6 vs Drafton combined publication; exact record values, no geometric reclassification"})
}

/// Transfer the original recognition/6 publication into a STEP-local identity
/// namespace. Keep the original numerical parameters and proof statuses intact.
/// The ordered domain has already been established by the independent STEP
/// mapping; no recognizer is called again here.
pub(crate) fn step_feature_inventory(
    step: &crate::step_upstream::MappedStep,
    geometry_id: cad_ir::GeometryId,
    result: &BRepRecognition,
) -> Result<Value, String> {
    use quiddity::recognition::FaceAccounting;
    crate::step_upstream::validate_ordered_domain(&step.brep, &step.part)?;
    let document = result.native_recognition_document.as_ref()
        .ok_or("原版 recognition/6 文档缺失")?;
    if !complete_native_document(document, step.part.faces.len()) {
        return Err("原版 recognition/6 文档不完整或契约不匹配".into());
    }
    let face_ids: Vec<_> = step.brep.faces.iter().map(|face| face.id).collect();
    let edge_ids: Vec<_> = step.brep.edges.iter().take(step.part.edges.len()).map(|edge| edge.id).collect();
    let records: BTreeMap<_, _> = document.records.iter().map(|record| (record.id.as_str(), record)).collect();
    if records.len() != document.records.len() || records.contains_key("") {
        return Err("原版特征 ID 重复或为空".into());
    }
    let mapped_faces = |indices: &[usize]| -> Result<Vec<u64>, String> {
        Ok(map_face_indices(indices, &face_ids)?.into_iter().map(|id| id.0).collect())
    };
    let mut features = Vec::with_capacity(document.records.len());
    let mut family_counts = BTreeMap::<String, [usize; 3]>::new();
    for record in &document.records {
        let mut members = BTreeSet::new();
        for member in &record.members {
            if member == &record.id || !members.insert(member.as_str()) || !records.contains_key(member.as_str()) {
                return Err(format!("原版特征 {} 的成员身份无效：{member}", record.id));
            }
        }
        let parameters = Value::Object(record.parameters.clone());
        let edges = map_edge_indices(&parse_edge_indices(&parameters)?, &edge_ids)?;
        let mut claimed: Vec<_> = record.claimed_faces().collect();
        claimed.sort_unstable();
        claimed.dedup();
        let counts = family_counts.entry(record.family.clone()).or_default();
        if record.is_refusal() {
            counts[2] += 1;
        } else if record.evidence_status == quiddity::recognition::EvidenceStatus::Verified {
            counts[0] += 1;
        } else {
            counts[1] += 1;
        }
        features.push(serde_json::json!({
            "id":record.id, "family":record.family, "record_type":record.record_type,
            "evidence_status":record.evidence_status, "refusal":record.is_refusal(),
            "defining_face_ids":mapped_faces(&record.faces)?,
            "constituent_face_ids":mapped_faces(&record.constituent_faces)?,
            "claimed_face_ids":mapped_faces(&claimed)?,
            "defining_edge_ids":edges.iter().map(|id|id.0).collect::<Vec<_>>(),
            "members":record.members, "parameters":parameters
        }));
    }
    let accounting = document.face_accounting.as_ref().ok_or("原版面归属清单缺失")?;
    if accounting.len() != face_ids.len() {
        return Err("原版面归属清单与 STEP Face 数量不一致".into());
    }
    let mut ownership = Vec::with_capacity(accounting.len());
    for (index, entry) in accounting.iter().enumerate() {
        match entry {
            FaceAccounting::Feature { record_ids } | FaceAccounting::Supporting { record_ids } => {
                if record_ids.iter().any(|id| !records.contains_key(id.as_str())) {
                    return Err(format!("Face {} 的原版面归属引用不存在", face_ids[index].0));
                }
            }
            FaceAccounting::Refused { refusals } => {
                if refusals.iter().any(|refusal| !records.contains_key(refusal.record_id.as_str())) {
                    return Err(format!("Face {} 的原版拒绝记录引用不存在", face_ids[index].0));
                }
            }
            _ => {}
        }
        ownership.push(serde_json::json!({"face_id":face_ids[index].0,"accounting":entry}));
    }
    let patterned_holes: BTreeSet<_> = document.records.iter()
        .filter(|record| record.family == "hole_patterns")
        .flat_map(|record| record.members.iter().map(String::as_str)).collect();
    let mut grouped_holes = BTreeSet::new();
    let mut hole_sets = Vec::with_capacity(document.hole_sets.len());
    for set in &document.hole_sets {
        let mut members = BTreeSet::new();
        let mut member_faces = BTreeSet::new();
        for id in &set.members {
            let member = records.get(id.as_str()).ok_or("原版同规格孔集合成员缺失")?;
            if !members.insert(id.as_str()) || !grouped_holes.insert(id.as_str())
                || patterned_holes.contains(id.as_str()) || member.family != "holes" || member.is_refusal() {
                return Err(format!("原版同规格孔集合成员无效：{id}"));
            }
            member_faces.extend(member.faces.iter().copied());
        }
        if members.len() < 2 || !set.diameter.is_finite() || set.diameter <= 0.0 {
            return Err("原版同规格孔集合参数无效".into());
        }
        if member_faces.into_iter().collect::<Vec<_>>() != set.faces {
            return Err("原版同规格孔集合与成员定义面不一致".into());
        }
        hole_sets.push(serde_json::json!({"members":set.members,"face_ids":mapped_faces(&set.faces)?,"diameter":set.diameter}));
    }
    let family_counts: BTreeMap<_, _> = family_counts.into_iter().map(|(family, counts)| {
        (family, serde_json::json!({"verified":counts[0],"unproved":counts[1],"refused":counts[2]}))
    }).collect();
    Ok(serde_json::json!({
        "schema":"drafton.step-feature-inventory.v1", "geometry_id":geometry_id.0,
        "engine":document.package, "source_schema":document.schema_version,
        "coordinate_space":document.coordinate_space, "frame":document.frame,
        "run_mode":document.run_mode,"input_repairs":document.input_repairs,
        "features":features,"face_accounting":ownership,"hole_sets":hole_sets,"family_counts":family_counts,
        "source_topology":step.source_map(),"face_accounting_count":accounting.len(),
        "parameters_use_original_indices":true,"ground_truth_accuracy_verified":false
    }))
}

/// Match only a unique original verified family + defining-face set. The
/// reference has its own family order and is not matched by record ordinal.
/// Distinct or ambiguous records stay visible instead of being greedily paired.
fn compare_native_reference_records(
    original: &[quiddity::recognition::Record],
    mapped: &[RecognizedFeature],
) -> Value {
    use quiddity::features::evidence::EvidenceStatus;
    type Key = (String, Vec<usize>);
    fn key(family: &str, faces: &[usize]) -> Key {
        let mut faces = faces.to_vec();
        faces.sort_unstable();
        (family.to_owned(), faces)
    }
    let mut reference_groups: BTreeMap<Key, Vec<&quiddity::recognition::Record>> = BTreeMap::new();
    let mut mapped_groups: BTreeMap<Key, Vec<&RecognizedFeature>> = BTreeMap::new();
    // Original verified, mapped, uniquely matched, exact constituents,
    // exact parameters, unproved, refusal, excluded supporting records.
    let mut counts: BTreeMap<String, [usize; 8]> = BTreeMap::new();
    for r in original {
        let row = counts.entry(r.family.clone()).or_default();
        if r.is_refusal() { row[6] += 1; continue; }
        let raw = Value::Object(r.parameters.clone());
        if quiddity_record_role(&r.family, &raw) == QuiddityRecordRole::SupportingEvidence {
            row[7] += 1;
            continue;
        }
        if r.evidence_status != EvidenceStatus::Verified { row[5] += 1; continue; }
        row[0] += 1;
        reference_groups.entry(key(&r.family, &r.faces)).or_default().push(r);
    }
    for f in mapped {
        counts.entry(f.family.clone()).or_default()[1] += 1;
        mapped_groups.entry(key(&f.family, &f.defining_face_indices)).or_default().push(f);
    }
    let keys: BTreeSet<_> = reference_groups.keys().chain(mapped_groups.keys()).cloned().collect();
    let mut details = Vec::new();
    let mut exact = true;
    for k in keys {
        let originals = reference_groups.get(&k).map(Vec::as_slice).unwrap_or(&[]);
        let published = mapped_groups.get(&k).map(Vec::as_slice).unwrap_or(&[]);
        let row = counts.get_mut(&k.0).expect("family counted");
        let mut constituent_equal = false;
        let mut parameters_equal = false;
        let outcome = match (originals, published) {
            ([r], [f]) if !k.1.is_empty() => {
                row[2] += 1;
                constituent_equal = key(&r.family, &r.constituent_faces).1
                    == key(&f.family, &f.constituent_face_indices).1;
                parameters_equal = Value::Object(r.parameters.clone()) == f.parameters;
                row[3] += usize::from(constituent_equal);
                row[4] += usize::from(parameters_equal);
                if constituent_equal && parameters_equal { "exact" } else { "record_difference" }
            }
            ([], _) => "only_drafton_evidence",
            (_, []) => "only_native_recognition",
            _ => "ambiguous_identity",
        };
        exact &= outcome == "exact";
        details.push(serde_json::json!({"family":k.0,"defining_face_indices":k.1,
            "native_record_ids":originals.iter().map(|r|r.id.as_str()).collect::<Vec<_>>(),
            "drafton_evidence_indices":published.iter().map(|f|f.native_recognition_id.is_none().then_some(f.evidence_index)).collect::<Vec<_>>(),
            "drafton_native_recognition_ids":published.iter().map(|f|f.native_recognition_id.as_deref()).collect::<Vec<_>>(),
            "outcome":outcome,"constituent_faces_exact":constituent_equal,"parameters_exact":parameters_equal}));
    }
    let families: BTreeMap<_,_> = counts.into_iter().map(|(family,c)| (family,
        serde_json::json!({"native_verified":c[0],"drafton_accepted":c[1],"unique_face_matches":c[2],
            "exact_constituent_matches":c[3],"exact_parameter_matches":c[4],
            "native_unproved":c[5],"native_refusals":c[6],"native_support":c[7]}))).collect();
    serde_json::json!({"exact_verified_record_parity":exact,"families":families,"records":details,
        "ground_truth_accuracy_verified":false})
}

/// Verifies the publication adapter, not the recognizer. All physical values
/// stay in the original Quiddity record; only arena indices become source IDs.
pub(crate) fn verify_evidence_inventory(
    original: &quiddity::evidence_view::EvidenceDocument,
    mapped: &BRepRecognition,
    brep: Option<&BRepTopology>,
) -> Result<(), String> {
    let faces = brep.map(|b| b.faces.iter().map(|f| f.id).collect::<Vec<_>>());
    let edges = brep.map(|b| b.edges.iter().take(original.edge_sources.len()).map(|e| e.id).collect::<Vec<_>>());
    let features = mapped.features.iter().map(|f| (f.evidence_index, f)).collect::<BTreeMap<_,_>>();
    let supports = mapped.supporting_evidence.iter().map(|f| (f.evidence_index, f)).collect::<BTreeMap<_,_>>();
    if features.len() != mapped.features.len() || supports.len() != mapped.supporting_evidence.len()
        || original.candidates.len() != mapped.candidate_count
        || original.rejected_candidates.len() != mapped.rejected_candidate_count {
        return Err("Quiddity inventory duplicate or count mismatch".into());
    }
    validate_topology_indices(&original.rejected_candidates, original.candidates.len(), "candidate")?;
    let mut expected_features = 0;
    let mut expected_supports = 0;
    for (i, record) in original.features.iter().enumerate() {
        let mismatch = || format!("Quiddity {}[{}] (evidence {i}) lost or changed in Drafton mapping", record.family, record.index);
        let check_ids = |indices: &[usize], ids: &[TopologyId]| -> Result<bool, String> {
            Ok(match &faces {
                Some(source) => map_face_indices(indices, source)?.as_slice() == ids,
                None => ids.is_empty(),
            })
        };
        let check_groups = |groups: &[Vec<TopologyId>]| -> Result<bool,String> {
            Ok(match &faces {
                Some(source) => map_face_groups(&record.instance_faces, source)?.as_slice() == groups,
                None => groups.is_empty(),
            })
        };
        match quiddity_record_role(record.family, &record.record) {
            QuiddityRecordRole::Feature => {
                expected_features += 1;
                let f = features.get(&i).ok_or_else(|| mismatch())?;
                let raw_edges = parse_edge_indices(&record.record)?;
                let edge_ids_match = match &edges {
                    Some(source) => map_edge_indices(&raw_edges, source)? == f.defining_edges,
                    None => f.defining_edges.is_empty(),
                };
                if f.family != record.family || f.family_record_index != record.index
                    || f.parameters != record.record
                    || f.native_member_evidence_indices != record.members
                    || f.defining_face_indices != record.defining_faces
                    || f.constituent_face_indices != record.constituent_faces
                    || f.host_face_indices != record.host_faces
                    || f.instance_face_group_indices != record.instance_faces
                    || f.defining_edge_indices != raw_edges || !edge_ids_match
                    || !check_ids(&record.defining_faces, &f.defining_faces)?
                    || !check_ids(&record.constituent_faces, &f.constituent_faces)?
                    || !check_ids(&record.host_faces, &f.host_faces)?
                    || !check_groups(&f.instance_face_groups)? {
                    return Err(mismatch());
                }
            }
            QuiddityRecordRole::SupportingEvidence => {
                expected_supports += 1;
                let f = supports.get(&i).ok_or_else(|| mismatch())?;
                if f.family != record.family || f.family_record_index != record.index
                    || f.record != record.record || f.defining_face_indices != record.defining_faces
                    || f.constituent_face_indices != record.constituent_faces
                    || f.host_face_indices != record.host_faces
                    || f.instance_face_group_indices != record.instance_faces
                    || !check_ids(&record.defining_faces, &f.defining_faces)?
                    || !check_ids(&record.constituent_faces, &f.constituent_faces)?
                    || !check_ids(&record.host_faces, &f.host_faces)?
                    || !check_groups(&f.instance_face_groups)? {
                    return Err(mismatch());
                }
            }
            QuiddityRecordRole::Refusal => {}
            QuiddityRecordRole::Unknown => return Err(mismatch()),
        }
    }
    if expected_features != features.len() || expected_supports != supports.len() {
        return Err("Drafton published extra Quiddity records".into());
    }
    verify_native_member_links(&mapped.features, original.features.len())?;
    Ok(())
}

/// Rebuild the expected relation inventory strictly from the already audited
/// original evidence indices; this is a publication check, not recognition.
fn verify_native_member_links(features: &[RecognizedFeature], evidence_len: usize) -> Result<(), String> {
    let positions: HashMap<usize, usize> = features.iter().enumerate()
        .map(|(i, f)| (f.evidence_index, i)).collect();
    if positions.len() != features.len() {
        return Err("duplicate native feature identity while auditing members".into());
    }
    let mut expected = vec![Vec::<(FeatureRelationKind, Vec<usize>)>::new(); features.len()];
    for (owner, feature) in features.iter().enumerate() {
        if feature.native_member_evidence_indices.is_empty() { continue; }
        let kind = member_relation_kind(&feature.family)
            .ok_or_else(|| format!("{} has no native member role", feature.family))?;
        let members = resolve_evidence_members(&feature.native_member_evidence_indices,
            evidence_len, &positions, owner)?;
        expected[owner].push((kind, members.clone()));
        for member in members {
            expected[member].push((kind, vec![owner]));
        }
    }
    for (i, (feature, expected)) in features.iter().zip(expected).enumerate() {
        let observed: Vec<_> = feature.relations.iter()
            .map(|r| (r.kind, r.related_feature_indices.clone())).collect();
        if observed != expected {
            return Err(format!("Quiddity member relation mismatch at mapped feature {i} ({})", feature.family));
        }
    }
    Ok(())
}

fn parse_edge_indices(record: &Value) -> Result<Vec<usize>, String> {
    let Some(value) = record.get("edges") else { return Ok(Vec::new()) };
    let values = value.as_array()
        .ok_or_else(|| "edges 字段不是索引数组".to_string())?;
    values.iter().enumerate().map(|(position, value)| {
        value.as_u64()
            .and_then(|index| usize::try_from(index).ok())
            .ok_or_else(|| format!("edges[{position}] 不是有效的非负整数索引"))
    }).collect()
}

fn map_edge_indices(indices: &[usize], edge_ids: &[TopologyId]) -> Result<Vec<TopologyId>, String> {
    validate_topology_indices(indices, edge_ids.len(), "Edge")?;
    let mut ids = Vec::with_capacity(indices.len());
    for index in indices {
        let id = edge_ids.get(*index)
            .ok_or_else(|| format!("Quiddity Edge 索引 {index} 超出源 B-Rep Edge 数量 {}。", edge_ids.len()))?;
        ids.push(*id);
    }
    ids.sort_unstable();
    Ok(ids)
}

fn vector_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn vector_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vector_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn vector_unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let length = vector_dot(v, v).sqrt();
    (length.is_finite() && length > 1.0e-12).then(|| v.map(|value| value / length))
}

fn boundary_outward_tangent_at_vertex(
    brep: &BRepTopology,
    edge: &cad_ir::topology::BRepEdge,
    vertex_id: TopologyId,
) -> Option<[f64; 3]> {
    let vertex = brep.vertices.iter().find(|vertex| vertex.id == vertex_id)?;
    let point = vertex.point.0;
    let tangent = match &edge.curve {
        CurveGeometry::Line { direction, .. } => direction.0,
        CurveGeometry::Circle { center, axis, .. } => {
            vector_cross(axis.0, vector_sub(point, center.0))
        }
        // Ellipse's major direction and B-spline derivatives are not present in this
        // kernel-neutral edge descriptor. Never infer continuity from control polygons.
        CurveGeometry::Ellipse { .. }
        | CurveGeometry::BSpline(_)
        | CurveGeometry::Other { .. } => return None,
    };
    let tangent = vector_unit(tangent)?;
    let oriented_start = edge.oriented_start_vertex(edge.orientation)?;
    let orientation_sign = if edge.orientation == Orientation::Reversed { -1.0 } else { 1.0 };
    let along_edge = tangent.map(|value| value * orientation_sign);
    Some(if vertex_id == oriented_start {
        along_edge
    } else {
        along_edge.map(|value| -value)
    })
}

fn transition_boundary_chains(
    brep: &BRepTopology,
    treatment_faces: &BTreeSet<TopologyId>,
) -> Vec<TransitionBoundaryChain> {
    let Ok(graph)=BrepAag::index(brep)else{return Vec::new();};
    transition_boundary_chains_with_aag(brep,&graph,treatment_faces)
}
fn transition_boundary_chains_with_aag(brep:&BRepTopology,graph:&BrepAag,treatment_faces:&BTreeSet<TopologyId>)->Vec<TransitionBoundaryChain>{
    if treatment_faces.is_empty(){return Vec::new();}
    let mut edge_ends=BTreeMap::<TopologyId,(TopologyId,TopologyId)>::new();
    for (&edge_id,incidence) in graph.edges(){
        if !matches!(incidence.topology,EdgeTopology::Boundary|EdgeTopology::Manifold){continue;}
        let feature_faces = incidence.faces.iter()
            .filter(|face| treatment_faces.contains(face)).copied().collect::<Vec<_>>();
        if feature_faces.len() != 1 { continue; }
        let feature_face = feature_faces[0];
        // A repeated use on one face is normally a periodic seam, not a treatment boundary.
        if incidence.uses.get(&feature_face).copied().unwrap_or(1)>1 {
            continue;
        }
        let Some(edge)=graph.edge(brep,edge_id)else{continue;};
        let endpoints = match edge.vertices.as_slice() {
            [vertex] if edge.is_closed => (*vertex, *vertex),
            [a, b] if a != b => (*a, *b),
            [a, b] if a == b && edge.is_closed => (*a, *b),
            // A one-vertex non-closed edge is a degenerate topological edge, not a
            // closed boundary chain. Zero-vertex edges cannot be joined reliably.
            _ => continue,
        };
        edge_ends.insert(edge_id,endpoints);
    }
    if edge_ends.is_empty() { return Vec::new(); }

    let mut vertex_edges = BTreeMap::<TopologyId, Vec<TopologyId>>::new();
    for (edge_id, (a, b)) in &edge_ends {
        vertex_edges.entry(*a).or_default().push(*edge_id);
        vertex_edges.entry(*b).or_default().push(*edge_id);
    }
    for edges in vertex_edges.values_mut() { edges.sort_unstable(); }

    let mut remaining: BTreeSet<_> = edge_ends.keys().copied().collect();
    let mut chains = Vec::new();
    while let Some(seed) = remaining.pop_first() {
        let mut component = BTreeSet::from([seed]);
        let mut stack = vec![seed];
        while let Some(edge_id) = stack.pop() {
            let Some((a, b)) = edge_ends.get(&edge_id).copied() else { continue };
            for vertex in [a, b] {
                if let Some(adjacent) = vertex_edges.get(&vertex) {
                    for neighbour in adjacent {
                        if remaining.remove(neighbour) {
                            component.insert(*neighbour);
                            stack.push(*neighbour);
                        }
                    }
                }
            }
        }

        let mut degree = BTreeMap::<TopologyId, usize>::new();
        for edge_id in &component {
            if let Some((a, b)) = edge_ends.get(edge_id) {
                *degree.entry(*a).or_default() += 1;
                *degree.entry(*b).or_default() += 1;
            }
        }
        let branched = degree.values().any(|degree| *degree > 2);
        let closed = !branched && !degree.is_empty() && degree.values().all(|degree| *degree == 2);
        let start = degree.iter().find_map(|(vertex, degree)| (*degree == 1).then_some(*vertex))
            .or_else(|| degree.keys().next().copied());
        let mut ordered_edges = Vec::with_capacity(component.len());
        let mut current = start;
        let mut used = BTreeSet::new();
        if !branched {
            while let Some(vertex) = current {
                let next = vertex_edges.get(&vertex).into_iter().flatten()
                    .filter(|edge| component.contains(*edge) && !used.contains(*edge))
                    .copied().min();
                let Some(edge_id) = next else { break };
                used.insert(edge_id);
                ordered_edges.push(edge_id);
                let (a, b) = edge_ends[&edge_id];
                current = Some(if a == vertex { b } else { a });
            }
        }
        let traversal_complete = ordered_edges.len() == component.len();
        if !traversal_complete {
            // A branched component has no unique linear ordering. Keep a stable sorted
            // edge list for inspection, but never run continuity tests across arbitrary joins.
            ordered_edges = component.iter().copied().collect();
        }
        let end = current;
        let mut corner = false;
        let mut unknown = 0usize;
        let mut junctions = Vec::new();
        if traversal_complete {
            for pair in ordered_edges.windows(2) {
            let (a0, a1) = edge_ends[&pair[0]];
            let (b0, b1) = edge_ends[&pair[1]];
            let shared = [a0, a1].into_iter().find(|vertex| *vertex == b0 || *vertex == b1);
            let Some(vertex) = shared else { unknown += 1; continue };
            junctions.push(vertex);
            let (Some(first_edge), Some(second_edge)) = (graph.edge(brep,pair[0]), graph.edge(brep,pair[1])) else {
                unknown += 1; continue;
            };
            let (Some(first_tangent), Some(second_tangent)) = (
                boundary_outward_tangent_at_vertex(brep, first_edge, vertex),
                boundary_outward_tangent_at_vertex(brep, second_edge, vertex),
            ) else { unknown += 1; continue };
            // Outward tangents at a smooth join point in opposite directions.
            if 1.0 + vector_dot(first_tangent, second_tangent) > 1.0e-5 {
                corner = true;
            }
            }
        }
        if traversal_complete && closed && ordered_edges.len() > 1 {
            let first = ordered_edges[0];
            let last = *ordered_edges.last().unwrap();
            let (a0, a1) = edge_ends[&first];
            let (b0, b1) = edge_ends[&last];
            if let Some(vertex) = [a0, a1].into_iter().find(|vertex| *vertex == b0 || *vertex == b1) {
                junctions.push(vertex);
                let tangents = (
                    graph.edge(brep,first).and_then(|e|boundary_outward_tangent_at_vertex(brep,e,vertex)),
                    graph.edge(brep,last).and_then(|e|boundary_outward_tangent_at_vertex(brep,e,vertex)),
                );
                match tangents {
                    (Some(a), Some(b)) if 1.0 + vector_dot(a, b) <= 1.0e-5 => {},
                    (Some(_), Some(_)) => corner = true,
                    _ => unknown += 1,
                }
            } else {
                unknown += 1;
            }
        }
        let continuity = if branched || !traversal_complete {
            BoundaryContinuity::Branched
        } else if corner {
            BoundaryContinuity::Corner
        } else if unknown > 0 {
            BoundaryContinuity::Unknown
        } else if !junctions.is_empty() {
            BoundaryContinuity::Tangent
        } else {
            BoundaryContinuity::Unknown
        };
        chains.push(TransitionBoundaryChain {
            edge_ids: ordered_edges,
            start_vertex: start,
            end_vertex: if closed { start } else { end },
            closed,
            continuity,
            junction_count: junctions.len(),
            unknown_junction_count: unknown,
        });
    }
    chains.sort_by(|a, b| b.edge_ids.len().cmp(&a.edge_ids.len())
        .then(a.edge_ids.first().cmp(&b.edge_ids.first())));
    chains
}

fn json_vec3(value: Option<&Value>) -> Option<[f64; 3]> {
    let value = value?;
    // Quiddity publishes Placed<V3> as { value: [x,y,z], frame: ... };
    // older/plain records may still provide the vector directly.
    let values = value.as_array()
        .or_else(|| value.get("value").and_then(Value::as_array))?;
    let point = [
        values.first()?.as_f64()?,
        values.get(1)?.as_f64()?,
        values.get(2)?.as_f64()?,
    ];
    point.iter().all(|value| value.is_finite()).then_some(point)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DrawingAnnotationKind {
    HoleCenterline,
    HoleCallout,
    FilletRadius,
    ChamferCallout,
    StepDiameter,
    OverallDimension,
    HolePatternCallout,
}

impl DrawingAnnotationKind {
    pub const fn label(self) -> &'static str {
        match self {
            Self::HoleCenterline => "孔中心线",
            Self::HoleCallout => "孔尺寸引出",
            Self::FilletRadius => "圆角半径标注",
            Self::ChamferCallout => "倒角标注",
            Self::StepDiameter => "阶梯直径标注",
            Self::OverallDimension => "视图总体尺寸",
            Self::HolePatternCallout => "孔阵列标注",
        }
    }
}

#[derive(Clone, Debug)]
pub struct DrawingAnnotationCandidate {
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub feature_index: Option<usize>,
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub feature_family: String,
    pub view: ProjectionView,
    pub kind: DrawingAnnotationKind,
    pub text: String,
    pub anchor: [f64; 2],
    /// Pairs of points: one line for a leader/axis, two for a circular-hole centre mark.
    pub geometry: Vec<[f64; 2]>,
    pub source: ProjectionSource,
    /// Additional exact source entities that jointly support a dimension candidate.
    pub related_sources: Vec<ProjectionSource>,
}

#[cfg(test)]
fn annotation_source(feature: &RecognizedFeature) -> Option<ProjectionSource> {
    feature.defining_faces.first().copied()
        .or_else(|| feature.constituent_faces.first().copied())
        .map(ProjectionSource::Face)
        .or_else(|| feature.defining_edges.first().copied().map(ProjectionSource::Edge))
        .or_else(|| feature.boundary_edges.first().copied().map(ProjectionSource::Edge))
}

#[cfg(test)]
fn json_f64(value: Option<&Value>) -> Option<f64> {
    let value = value?;
    value.as_f64().or_else(|| value.get("value").and_then(Value::as_f64))
}

#[cfg(test)]
fn json_axis_vector(value: Option<&Value>) -> Option<[f64; 3]> {
    if let Some(vector) = json_vec3(value) {
        return vector_unit(vector);
    }
    match value?.as_str()? {
        "x" => Some([1.0, 0.0, 0.0]),
        "y" => Some([0.0, 1.0, 0.0]),
        "z" => Some([0.0, 0.0, 1.0]),
        _ => None,
    }
}

#[cfg(test)]
fn format_mm(value: f64) -> String {
    let value = format!("{value:.2}");
    value.trim_end_matches('0').trim_end_matches('.').to_string()
}

// Share Haecceity's original camera frame with HLR and annotation placement.
#[cfg(test)]
type DrawingCamera = quiddity::kernel::hlr::View;

/// Build conservative, source-linked annotation candidates from accepted B-rep features.
/// These are measured geometry candidates; final collision-aware placement/rendering remains
/// the responsibility of the drawing layout engine.
#[cfg(test)]
pub fn build_drawing_annotation_candidates(
    features: &[RecognizedFeature],
    views: &[ProjectionView],
) -> Vec<DrawingAnnotationCandidate> {
    let mut candidates = Vec::new();
    for (feature_index, feature) in features.iter().enumerate() {
        let source = annotation_source(feature).or_else(|| {
            feature.relations.iter()
                .find(|relation| relation.kind == FeatureRelationKind::PatternMember)
                .and_then(|relation| relation.related_feature_indices.first())
                .and_then(|index| features.get(*index))
                .and_then(annotation_source)
        });
        let Some(source) = source else { continue };
        for view in views {
            let (toward, up) = view.camera();
            let Some(camera) = DrawingCamera::new(toward, up) else { continue };
            match feature.family.as_str() {
                "holes" => {
                    let (Some(location), Some(axis), Some(diameter), Some(depth)) = (
                        json_vec3(feature.parameters.get("location")),
                        json_vec3(feature.parameters.get("axis")).and_then(vector_unit),
                        json_f64(feature.parameters.get("diameter")),
                        json_f64(feature.parameters.get("depth")),
                    ) else { continue };
                    if !diameter.is_finite() || diameter <= 0.0 || !depth.is_finite() || depth <= 0.0 {
                        continue;
                    }
                    let anchor = camera.map(location);
                    let projected_axis = [
                        vector_dot(axis, camera.x),
                        vector_dot(axis, camera.y),
                    ];
                    let axis_length = (projected_axis[0] * projected_axis[0]
                        + projected_axis[1] * projected_axis[1]).sqrt();
                    let center_geometry = if axis_length > 1.0e-8 {
                        let half = depth.max(diameter * 2.0) * 0.5;
                        let direction = [projected_axis[0] / axis_length, projected_axis[1] / axis_length];
                        vec![
                            [anchor[0] - direction[0] * half, anchor[1] - direction[1] * half],
                            [anchor[0] + direction[0] * half, anchor[1] + direction[1] * half],
                        ]
                    } else {
                        let half = diameter * 0.5;
                        vec![
                            [anchor[0] - half, anchor[1]], [anchor[0] + half, anchor[1]],
                            [anchor[0], anchor[1] - half], [anchor[0], anchor[1] + half],
                        ]
                    };
                    let is_primary_coaxial = feature.relations.iter()
                        .find(|relation| relation.kind == FeatureRelationKind::CoaxialHoleAxis)
                        .map(|relation| relation.related_feature_indices.iter()
                            .all(|related_index| *related_index > feature_index))
                        .unwrap_or(true);
                    if is_primary_coaxial {
                        candidates.push(DrawingAnnotationCandidate {
                            feature_index: Some(feature_index),
                            feature_family: feature.family.clone(),
                            view: *view,
                            kind: DrawingAnnotationKind::HoleCenterline,
                            text: String::new(),
                            anchor,
                            geometry: center_geometry,
                            source,
            related_sources: Vec::new(),
                        });
                    }
                    let mut text = format!("⌀{}", format_mm(diameter));
                    match feature.parameters.get("bottom").and_then(Value::as_str) {
                        Some("through") => text.push_str(" 通"),
                        Some("flat") => text.push_str(&format!(" 盲孔深{}", format_mm(depth))),
                        Some("drill_point") => text.push_str(&format!(" 钻尖底深{}", format_mm(depth))),
                        _ => text.push_str("（孔底未确认，深度未标注）"),
                    }
                    if let Some(cbore) = feature.parameters.get("cbore") {
                        if let (Some(d), Some(h)) = (
                            json_f64(cbore.get("diameter")),
                            json_f64(cbore.get("depth")),
                        ) {
                            text.push_str(&format!("；沉孔 ⌀{} 深{}", format_mm(d), format_mm(h)));
                        }
                    }
                    if let Some(spotface) = feature.parameters.get("spotface") {
                        if let (Some(d), Some(h)) = (
                            json_f64(spotface.get("diameter")),
                            json_f64(spotface.get("depth")),
                        ) {
                            text.push_str(&format!("；锪平 ⌀{} 深{}", format_mm(d), format_mm(h)));
                        }
                    }
                    if let Some(csink) = feature.parameters.get("csink") {
                        if let (Some(d), Some(angle)) = (
                            json_f64(csink.get("major_diameter")),
                            json_f64(csink.get("included_angle")),
                        ) {
                            text.push_str(&format!("；锥沉孔 ⌀{}×{}°", format_mm(d), format_mm(angle)));
                            if let Some(csink_depth) = json_f64(csink.get("depth")) {
                                text.push_str(&format!(" 深{}", format_mm(csink_depth)));
                            }
                        }
                    }
                    for (step_key, label) in [
                        ("outer_steps", "外侧阶梯孔"),
                        ("far_steps", "远端阶梯孔"),
                    ] {
                        if let Some(steps) = feature.parameters.get(step_key).and_then(Value::as_array) {
                            for step in steps {
                                if let (Some(d), Some(h)) = (
                                    json_f64(step.get("diameter")),
                                    json_f64(step.get("depth")),
                                ) {
                                    text.push_str(&format!("；{} ⌀{} 深{}", label, format_mm(d), format_mm(h)));
                                }
                            }
                        }
                    }
                    if let Some(chamfers) = feature.parameters.get("mouth_chamfers").and_then(Value::as_array) {
                        for chamfer in chamfers {
                            if let (Some(d), Some(angle)) = (
                                json_f64(chamfer.get("diameter")),
                                json_f64(chamfer.get("angle")),
                            ) {
                                text.push_str(&format!("；孔口倒角 ⌀{}×{}°", format_mm(d), format_mm(angle)));
                            }
                        }
                    }
                    if let Some(obstructions) = feature.parameters.get("exit_obstructions").and_then(Value::as_array) {
                        for obstruction in obstructions {
                            if let Some(fraction) = json_f64(obstruction.get("covered_fraction")) {
                                if fraction.is_finite() && fraction > 0.0 {
                                    text.push_str(&format!("；出口遮挡 {:.0}%", fraction.clamp(0.0, 1.0) * 100.0));
                                }
                            }
                        }
                    }
                    let offset = (diameter * 1.5).max(3.0);
                    let callout = [anchor[0] + offset, anchor[1] + offset];
                    candidates.push(DrawingAnnotationCandidate {
                        feature_index: Some(feature_index),
                        feature_family: feature.family.clone(),
                        view: *view,
                        kind: DrawingAnnotationKind::HoleCallout,
                        text,
                        anchor: callout,
                        geometry: vec![anchor, callout],
                        source,
            related_sources: Vec::new(),
                    });
                }
                "fillets" | "blends" | "fillet_chains" => {
                    let (Some(at), Some(radius)) = (
                        json_vec3(feature.parameters.get("at")),
                        json_f64(feature.parameters.get("radius")),
                    ) else { continue };
                    if !radius.is_finite() || radius <= 0.0 { continue; }
                    let point = camera.map(at);
                    let offset = radius.max(2.0);
                    let anchor = [point[0] + offset, point[1] + offset];
                    candidates.push(DrawingAnnotationCandidate {
                        feature_index: Some(feature_index),
                        feature_family: feature.family.clone(),
                        view: *view,
                        kind: DrawingAnnotationKind::FilletRadius,
                        text: format!("R{}", format_mm(radius)),
                        anchor,
                        geometry: vec![point, anchor],
                        source,
            related_sources: Vec::new(),
                    });
                }
                "chamfers" | "oriented_chamfers" | "internal_bevels" => {
                    let Some(at) = json_vec3(feature.parameters.get("at")) else { continue };
                    let point = camera.map(at);
                    let (text, offset) = match (
                        json_f64(feature.parameters.get("leg1")),
                        json_f64(feature.parameters.get("leg2")),
                        json_f64(feature.parameters.get("angle")),
                    ) {
                        (Some(leg1), Some(leg2), Some(angle))
                            if leg1.is_finite() && leg2.is_finite() && angle.is_finite()
                                && leg1 > 0.0 && leg2 > 0.0 =>
                            (format!("{}×{} / {}°", format_mm(leg1), format_mm(leg2), format_mm(angle)), leg1.max(leg2)),
                        _ => match json_f64(feature.parameters.get("length")) {
                            Some(length) if length.is_finite() && length > 0.0 =>
                                (format!("倒角长度 {}", format_mm(length)), length),
                            _ => continue,
                        },
                    };
                    let offset = offset.max(2.0);
                    let anchor = [point[0] + offset, point[1] + offset];
                    candidates.push(DrawingAnnotationCandidate {
                        feature_index: Some(feature_index),
                        feature_family: feature.family.clone(),
                        view: *view,
                        kind: DrawingAnnotationKind::ChamferCallout,
                        text,
                        anchor,
                        geometry: vec![point, anchor],
                        source,
            related_sources: Vec::new(),
                    });
                }
                "hole_patterns" => {
                    let Some(relation) = feature.relations.iter()
                        .find(|relation| relation.kind == FeatureRelationKind::PatternMember)
                    else { continue };
                    let members = relation.related_feature_indices.iter()
                        .filter_map(|index| features.get(*index))
                        .filter(|member| member.family == "holes")
                        .collect::<Vec<_>>();
                    if members.len() < 2 { continue; }
                    let locations = members.iter()
                        .filter_map(|member| json_vec3(member.parameters.get("location")))
                        .collect::<Vec<_>>();
                    if locations.len() != members.len() { continue; }
                    let center = [
                        locations.iter().map(|point| point[0]).sum::<f64>() / locations.len() as f64,
                        locations.iter().map(|point| point[1]).sum::<f64>() / locations.len() as f64,
                        locations.iter().map(|point| point[2]).sum::<f64>() / locations.len() as f64,
                    ];
                    let diameter = members.first()
                        .and_then(|member| member.parameters.get("diameter"))
                        .and_then(|value| json_f64(Some(value)));
                    let uniform_diameter = diameter.filter(|diameter| members.iter().all(|member| {
                        json_f64(member.parameters.get("diameter"))
                            .is_some_and(|other| (other - *diameter).abs() <= 1.0e-6)
                    }));
                    let text = uniform_diameter.map(|diameter| {
                        format!("{}×⌀{}", members.len(), format_mm(diameter))
                    }).unwrap_or_else(|| format!("{} 孔阵列", members.len()));
                    let point = camera.map(center);
                    let anchor = [point[0] + 5.0, point[1] + 5.0];
                    candidates.push(DrawingAnnotationCandidate {
                        feature_index: Some(feature_index),
                        feature_family: feature.family.clone(),
                        view: *view,
                        kind: DrawingAnnotationKind::HolePatternCallout,
                        text,
                        anchor,
                        geometry: vec![point, anchor],
                        source,
            related_sources: Vec::new(),
                    });
                }
                "turned_steps" => {
                    let (Some(profile), Some(diameter), Some(lo), Some(hi)) = (
                        feature.parameters.get("profile").filter(|value| !value.is_null()),
                        json_f64(feature.parameters.get("diameter")),
                        json_f64(feature.parameters.get("lo")),
                        json_f64(feature.parameters.get("hi")),
                    ) else { continue };
                    let (Some(origin), Some(axis)) = (
                        json_vec3(profile.get("axis_origin")),
                        json_axis_vector(profile.get("axis")),
                    ) else { continue };
                    if !diameter.is_finite() || diameter <= 0.0 || !lo.is_finite() || !hi.is_finite() {
                        continue;
                    }
                    let station = (lo + hi) * 0.5;
                    let point3 = [
                        origin[0] + axis[0] * station,
                        origin[1] + axis[1] * station,
                        origin[2] + axis[2] * station,
                    ];
                    let point = camera.map(point3);
                    let offset = diameter.max(2.0);
                    let anchor = [point[0] + offset, point[1] + offset];
                    candidates.push(DrawingAnnotationCandidate {
                        feature_index: Some(feature_index),
                        feature_family: feature.family.clone(),
                        view: *view,
                        kind: DrawingAnnotationKind::StepDiameter,
                        text: format!("⌀{}", format_mm(diameter)),
                        anchor,
                        geometry: vec![point, anchor],
                        source,
            related_sources: Vec::new(),
                    });
                }
                _ => {}
            }
        }
    }
    candidates
}

/// Overall projected width/height dimensions for orthographic views, measured from
/// the exact B-rep vertex envelope in millimetres and linked to a source Face.
#[cfg(test)]
fn sources_at_projected_extreme(
    curves: &[BRepProjectedCurve],
    axis: usize,
    value: f64,
    epsilon: f64,
) -> Vec<ProjectionSource> {
    let mut sources = BTreeSet::new();
    for curve in curves {
        if curve.points.iter().any(|point| {
            point[axis].is_finite() && (point[axis] - value).abs() <= epsilon
        }) {
            sources.insert(curve.source);
        }
    }
    sources.into_iter().collect()
}

#[cfg(test)]
fn split_primary_source(
    sources: Vec<ProjectionSource>,
) -> Option<(ProjectionSource, Vec<ProjectionSource>)> {
    let mut sources = sources.into_iter();
    let primary = sources.next()?;
    Some((primary, sources.collect()))
}

/// Overall orthographic dimensions measured from the actual HLR curves. Each dimension
/// links both extremal source entities; it never points at an arbitrary first B-rep face.
#[cfg(test)]
pub fn build_overall_dimension_candidates(
    views: &[(ProjectionView, &[BRepProjectedCurve])],
) -> Vec<DrawingAnnotationCandidate> {
    let mut candidates = Vec::new();
    for (view, curves) in views {
        if *view == ProjectionView::Isometric { continue; }
        let points = curves.iter().flat_map(|curve| curve.points.iter().copied())
            .filter(|point| point.iter().all(|value| value.is_finite()))
            .collect::<Vec<_>>();
        if points.is_empty() { continue; }
        let min_x = points.iter().map(|point| point[0]).fold(f64::INFINITY, f64::min);
        let max_x = points.iter().map(|point| point[0]).fold(f64::NEG_INFINITY, f64::max);
        let min_y = points.iter().map(|point| point[1]).fold(f64::INFINITY, f64::min);
        let max_y = points.iter().map(|point| point[1]).fold(f64::NEG_INFINITY, f64::max);
        let width = max_x - min_x;
        let height = max_y - min_y;
        let epsilon = (width.max(height) * 1.0e-8).max(1.0e-7);
        let offset = (width.max(height) * 0.08).max(3.0);

        if width.is_finite() && width > epsilon {
            let mut sources = sources_at_projected_extreme(curves, 0, min_x, epsilon);
            sources.extend(sources_at_projected_extreme(curves, 0, max_x, epsilon));
            sources.sort_unstable();
            sources.dedup();
            if let Some((source, related_sources)) = split_primary_source(sources) {
                let horizontal_y = min_y - offset;
                candidates.push(DrawingAnnotationCandidate {
                    feature_index: None,
                    feature_family: "overall_dimensions".into(),
                    view: *view,
                    kind: DrawingAnnotationKind::OverallDimension,
                    text: format_mm(width),
                    anchor: [(min_x + max_x) * 0.5, horizontal_y],
                    geometry: vec![
                        [min_x, horizontal_y], [max_x, horizontal_y],
                        [min_x, min_y], [min_x, horizontal_y],
                        [max_x, min_y], [max_x, horizontal_y],
                    ],
                    source,
                    related_sources,
                });
            }
        }
        if height.is_finite() && height > epsilon {
            let mut sources = sources_at_projected_extreme(curves, 1, min_y, epsilon);
            sources.extend(sources_at_projected_extreme(curves, 1, max_y, epsilon));
            sources.sort_unstable();
            sources.dedup();
            if let Some((source, related_sources)) = split_primary_source(sources) {
                let vertical_x = max_x + offset;
                candidates.push(DrawingAnnotationCandidate {
                    feature_index: None,
                    feature_family: "overall_dimensions".into(),
                    view: *view,
                    kind: DrawingAnnotationKind::OverallDimension,
                    text: format_mm(height),
                    anchor: [vertical_x, (min_y + max_y) * 0.5],
                    geometry: vec![
                        [vertical_x, min_y], [vertical_x, max_y],
                        [max_x, min_y], [vertical_x, min_y],
                        [max_x, max_y], [vertical_x, max_y],
                    ],
                    source,
                    related_sources,
                });
            }
        }
    }
    candidates
}


fn summarize_raw_cad_ir_topology(brep: &BRepTopology) -> GeometryTopologySummary {
    BrepAag::index(brep).map(|graph|summarize_aag_topology(brep,&graph)).unwrap_or_default()
}
pub fn summarize_aag_topology(brep:&BRepTopology,graph:&BrepAag)->GeometryTopologySummary {
    let mut summary = GeometryTopologySummary {
        face_count: brep.faces.len(),
        edge_count: brep.edges.len(),
        vertex_count: brep.vertices.len(),
        wire_count: Some(brep.wires.len()),
        loop_count: brep.loops.len(),
        coedge_count: Some(brep.coedges.len()),
        shell_count: Some(brep.shells.len()),
        solid_count: brep.solids.len(),
        region_count: Some(brep.regions.len()),
        ..GeometryTopologySummary::default()
    };
    for face in &brep.faces {
        *summary.surface_counts.entry(surface_label(&face.surface).into()).or_default() += 1;
    }
    for edge in &brep.edges {
        *summary.curve_counts.entry(curve_label(&edge.curve).into()).or_default() += 1;
    }
    for attr in graph.edges().values(){
        match attr.topology{
            EdgeTopology::Unreferenced=>summary.unreferenced_edges+=1,
            EdgeTopology::Boundary=>summary.boundary_edges+=1,
            EdgeTopology::Seam=>summary.seam_edges+=1,
            EdgeTopology::Ambiguous=>summary.ambiguous_edges+=1,
            EdgeTopology::NonManifold=>summary.non_manifold_edges+=1,
            _=>{}
        }
    }
    summary.adjacency_pairs=graph.pairs().len();
    summary.connected_face_regions=graph.components().values().copied().collect::<BTreeSet<_>>().len();
    apply_aag_adjacencies(graph,&mut summary,graph.dihedrals());
    summary
}

#[allow(dead_code)] // Retained compatibility or diagnostic interface.
fn summarize_part_topology(part: &Part) -> GeometryTopologySummary {
    let mut vertices = BTreeSet::new();
    for edge in &part.edges {
        vertices.insert(edge.vertices.0);
        vertices.insert(edge.vertices.1);
    }
    let mut summary = GeometryTopologySummary {
        face_count: part.faces.len(),
        edge_count: part.edges.len(),
        vertex_count: vertices.len(),
        loop_count: part.faces.iter().map(|face| face.loops.len()).sum(),
        solid_count: part.solids.len(),
        ..GeometryTopologySummary::default()
    };
    for face in &part.faces {
        let label = match &face.surface {
            Surface::Plane { .. } => "平面",
            Surface::Cylinder { .. } => "圆柱面",
            Surface::Cone { .. } => "圆锥面",
            Surface::Sphere { .. } => "球面",
            Surface::Torus { .. } => "环面",
            Surface::Freeform { .. } => "自由曲面",
            Surface::Other { .. } => "其他曲面",
            _ => "其他曲面",
        };
        *summary.surface_counts.entry(label.into()).or_default() += 1;
    }
    for edge in &part.edges {
        let label = match &edge.curve {
            Curve::Line { .. } => "直线",
            Curve::Circle { .. } => "圆弧/圆",
            Curve::Ellipse { .. } => "椭圆",
            Curve::Nurbs(_) => "NURBS 曲线",
            _ => "其他曲线",
        };
        *summary.curve_counts.entry(label.into()).or_default() += 1;
    }
    summarize_part_adjacency(part, &mut summary);
    if !part.solids.is_empty() {
        summarize_adjacency(part, &mut summary);
    }
    summary
}

#[allow(dead_code)] // Retained compatibility or diagnostic interface.
fn summarize_part_adjacency(part: &Part, summary: &mut GeometryTopologySummary) {
    let mut adjacency = BTreeMap::<usize, BTreeSet<usize>>::new();
    let mut pairs = BTreeSet::new();
    for adjacent in part.edge_faces() {
        let unique = adjacent.iter().copied().collect::<BTreeSet<_>>();
        match unique.len() {
            0 => summary.unreferenced_edges += 1,
            1 => summary.boundary_edges += 1,
            2 => {
                let mut pair = unique.into_iter();
                if let (Some(a), Some(b)) = (pair.next(), pair.next()) {
                    let pair = (a.min(b), a.max(b));
                    pairs.insert(pair);
                    adjacency.entry(a).or_default().insert(b);
                    adjacency.entry(b).or_default().insert(a);
                }
            }
            _ => summary.non_manifold_edges += 1,
        }
    }
    summary.adjacency_pairs = pairs.len();
    let mut visited = vec![false; part.faces.len()];
    for start in 0..part.faces.len() {
        if visited[start] { continue; }
        summary.connected_face_regions += 1;
        let mut stack = vec![start];
        visited[start] = true;
        while let Some(face) = stack.pop() {
            if let Some(neighbours) = adjacency.get(&face) {
                for neighbour in neighbours {
                    if *neighbour < visited.len() && !visited[*neighbour] {
                        visited[*neighbour] = true;
                        stack.push(*neighbour);
                    }
                }
            }
        }
    }
}

#[allow(dead_code)] // Retained compatibility or diagnostic interface.
fn summarize_adjacency(part: &Part, summary: &mut GeometryTopologySummary) {
    summary.convex_adjacencies = 0;
    summary.concave_adjacencies = 0;
    summary.smooth_adjacencies = 0;
    summary.unknown_adjacencies = 0;
    let edge_faces = part.edge_faces();
    let mut pairs = BTreeSet::new();
    for adjacent in edge_faces {
        let unique = adjacent.iter().copied().collect::<BTreeSet<_>>();
        if unique.len() == 2 {
            let mut pair = unique.into_iter();
            if let (Some(a), Some(b)) = (pair.next(), pair.next()) {
                pairs.insert((a.min(b), a.max(b)));
            }
        }
    }
    for (a, b) in pairs {
        match part.arc(a, b) {
            Some(BrepArc::Convex) => summary.convex_adjacencies += 1,
            Some(BrepArc::Concave) => summary.concave_adjacencies += 1,
            Some(BrepArc::Smooth) => summary.smooth_adjacencies += 1,
            Some(BrepArc::Unknown) | None => summary.unknown_adjacencies += 1,
            _ => summary.unknown_adjacencies += 1,
        }
    }
}

fn surface_label(surface: &SurfaceGeometry) -> &'static str {
    match surface {
        SurfaceGeometry::Plane { .. } => "平面",
        SurfaceGeometry::Cylinder { .. } => "圆柱面",
        SurfaceGeometry::Cone { .. } => "圆锥面",
        SurfaceGeometry::Sphere { .. } => "球面",
        SurfaceGeometry::Torus { .. } => "环面",
        SurfaceGeometry::BSpline(_) => "NURBS/自由曲面",
        SurfaceGeometry::Other { .. } => "其他曲面",
    }
}

fn curve_label(curve: &CurveGeometry) -> &'static str {
    match curve {
        CurveGeometry::Line { .. } => "直线",
        CurveGeometry::Circle { .. } => "圆弧/圆",
        CurveGeometry::Ellipse { .. } => "椭圆",
        CurveGeometry::BSpline(_) => "NURBS 曲线",
        CurveGeometry::Other { .. } => "其他曲线",
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ProjectionView {
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom,
    Isometric,
    /// Camera direction supplied by the 3D viewport at projection time.
    Custom,
}

impl ProjectionView {
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub const ORTHOGRAPHIC: [Self; 3] = [Self::Front, Self::Top, Self::Right];
    pub const ALL: [Self; 4] = [Self::Front, Self::Top, Self::Right, Self::Isometric];
    /// Six orthographic directions in a stable order for the basic-view menu.
    pub const SIX: [Self; 6] = [Self::Front, Self::Back, Self::Left, Self::Right, Self::Top, Self::Bottom];
    /// Every standard view direction, including isometric.
    pub const BASIC: [Self; 7] = [Self::Front, Self::Back, Self::Left, Self::Right, Self::Top, Self::Bottom, Self::Isometric];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Front => "主视图",
            Self::Back => "后视图",
            Self::Left => "左视图",
            Self::Right => "右视图",
            Self::Top => "俯视图",
            Self::Bottom => "仰视图",
            Self::Isometric => "等轴测",
            Self::Custom => "当前视图",
        }
    }

    pub fn from_label(label: &str) -> Option<Self> {
        Self::BASIC.into_iter().find(|view| view.label() == label)
    }

    pub const fn camera(self) -> ([f64; 3], [f64; 3]) {
        match self {
            Self::Front => ([0.0, -1.0, 0.0], [0.0, 0.0, 1.0]),
            Self::Back => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            Self::Left => ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            Self::Right => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            Self::Top => ([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
            Self::Bottom => ([0.0, 0.0, -1.0], [0.0, -1.0, 0.0]),
            Self::Isometric => ([1.0, -1.0, 1.0], [0.0, 0.0, 1.0]),
            // Custom directions are supplied explicitly to the HLR adapter.
            Self::Custom => ([0.0, -1.0, 0.0], [0.0, 0.0, 1.0]),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ProjectionSource {
    Edge(TopologyId),
    Face(TopologyId),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ProjectionCurveId {
    pub view: ProjectionView,
    pub source: ProjectionSource,
    pub segment_index: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProjectionCurveClass {
    Sharp,
    Smooth,
    Outline,
    Other,
}

#[derive(Clone, Debug)]
pub struct BRepProjectedCurve {
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    pub id: ProjectionCurveId,
    pub source: ProjectionSource,
    /// Deterministic segment ordinal within one source entity and camera.
    pub segment_index: usize,
    pub visible: bool,
    pub class: ProjectionCurveClass,
    pub points: Vec<[f64; 2]>,
    /// Original analytic interval from Haecceity, in mm; never reconstructed from display points.
    pub exact: Option<quiddity::kernel::hlr::Exact>,
}

pub(crate) struct BuiltPart {
    pub(crate) part: Part,
    pub(crate) diagnostics: Vec<String>,
}

fn validate_topology_indices(
    indices: &[usize],
    entity_count: usize,
    entity_kind: &str,
) -> Result<(), String> {
    let mut seen = BTreeSet::new();
    for index in indices {
        if *index >= entity_count {
            return Err(format!(
                "Quiddity {entity_kind} 索引 {index} 超出实体数量 {entity_count}。"
            ));
        }
        if !seen.insert(*index) {
            return Err(format!("Quiddity {entity_kind} 索引 {index} 重复出现。"));
        }
    }
    Ok(())
}

fn validate_feature_face_indices(
    defining: &[usize],
    constituent: &[usize],
    hosts: &[usize],
    instance_groups: &[Vec<usize>],
    face_count: usize,
) -> Result<(), String> {
    validate_topology_indices(defining, face_count, "Face")?;
    validate_topology_indices(constituent, face_count, "Face")?;
    validate_topology_indices(hosts, face_count, "Face")?;
    for (group_index, group) in instance_groups.iter().enumerate() {
        validate_topology_indices(group, face_count, "Face")
            .map_err(|error| format!("instance_faces[{group_index}]：{error}"))?;
    }
    Ok(())
}

fn map_face_indices(indices: &[usize], face_ids: &[TopologyId]) -> Result<Vec<TopologyId>, String> {
    validate_topology_indices(indices, face_ids.len(), "Face")?;
    let mut ids = Vec::with_capacity(indices.len());
    for index in indices {
        let id = face_ids.get(*index)
            .ok_or_else(|| format!("Quiddity Face 索引 {index} 超出源 B-Rep Face 数量 {}。", face_ids.len()))?;
        ids.push(*id);
    }
    ids.sort_unstable();
    Ok(ids)
}

fn map_face_groups(
    groups: &[Vec<usize>],
    face_ids: &[TopologyId],
) -> Result<Vec<Vec<TopologyId>>, String> {
    groups.iter().map(|group| map_face_indices(group, face_ids)).collect()
}

fn feature_geometry_tolerance_mm(
    source_brep: Option<&BRepTopology>,
    face_indices: &[usize],
    edge_indices: &[usize],
    unit_scale_to_mm: f64,
) -> f64 {
    let Some(brep) = source_brep else { return 1.0e-3 };
    let native_tolerance = face_indices.iter()
        .filter_map(|index| brep.faces.get(*index).map(|face| face.tolerance))
        .chain(edge_indices.iter().filter_map(|index| brep.edges.get(*index).map(|edge| edge.tolerance)))
        .filter(|tolerance| tolerance.is_finite() && *tolerance > 0.0)
        .fold(0.0_f64, f64::max);
    if native_tolerance <= 0.0 {
        1.0e-3
    } else {
        (native_tolerance * unit_scale_to_mm).clamp(1.0e-3, 5.0e-2)
    }
}

pub(crate) fn build_haecceity_part(brep: &BRepTopology, scale: f64) -> Result<BuiltPart, String> {
    build_haecceity_part_with_frames(brep,scale,&BRepParameterFrames::default())
}

pub(crate) fn build_haecceity_part_with_frames(brep: &BRepTopology, scale: f64, frames:&BRepParameterFrames) -> Result<BuiltPart, String> {
    frames.validate_for(brep)?;
    if !scale.is_finite() || scale <= 0.0 {
        return Err("B-Rep 长度单位换算比例必须是有限正数。".into());
    }
    if brep.faces.is_empty() || brep.edges.is_empty() {
        return Err("CAD-IR B-Rep 缺少 Face 或 Edge，不能建立 Quiddity 识别输入。".into());
    }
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

    let vertex_indices: HashMap<_, _> = brep.vertices.iter().enumerate()
        .map(|(index, vertex)| (vertex.id, index)).collect();
    let vertex_points: HashMap<_, _> = brep.vertices.iter()
        .map(|vertex| (vertex.id, scale_point(vertex.point, scale))).collect();
    let edge_indices: HashMap<_, _> = brep.edges.iter().enumerate()
        .map(|(index, edge)| (edge.id, index)).collect();
    let coedges: HashMap<_, _> = brep.coedges.iter()
        .map(|coedge| (coedge.id, coedge)).collect();
    let wires: HashMap<_, _> = brep.wires.iter()
        .map(|wire| (wire.id, wire)).collect();
    let shells: HashMap<_, _> = brep.shells.iter()
        .map(|shell| (shell.id, shell)).collect();

    let mut diagnostics = Vec::new();
    let mut edges = Vec::with_capacity(brep.edges.len());
    let mut synthetic_vertex = brep.vertices.len();

    for source in &brep.edges {
        let curve = convert_curve(&source.curve, scale, frames.curves.get(&source.id))
            .map_err(|error| format!("Edge {}：{error}", source.id.0))?;
        if !source.range.is_valid() {
            return Err(format!("Edge {} 的参数范围无效。", source.id.0));
        }
        let (start_vertex, end_vertex, start, end) = match source.vertices.as_slice() {
            [only] => {
                let index = *vertex_indices.get(only)
                    .ok_or_else(|| format!("Edge {} 引用了不存在的 Vertex {}。", source.id.0, only.0))?;
                let point = *vertex_points.get(only)
                    .ok_or_else(|| format!("Edge {} 的 Vertex 坐标不可用。", source.id.0))?;
                (index, index, point, point)
            }
            [first, second] => {
                let first_index = *vertex_indices.get(first)
                    .ok_or_else(|| format!("Edge {} 引用了不存在的 Vertex {}。", source.id.0, first.0))?;
                let first_point = *vertex_points.get(first)
                    .ok_or_else(|| format!("Edge {} 的起点坐标不可用。", source.id.0))?;
                if source.is_closed {
                    let second_point = *vertex_points.get(second)
                        .ok_or_else(|| format!("Edge {} 的闭合终点坐标不可用。", source.id.0))?;
                    let gap = (0..3).map(|axis| (first_point[axis] - second_point[axis]).powi(2)).sum::<f64>().sqrt();
                    let closure_tolerance_mm = (source.tolerance * scale).max(1.0e-6);
                    if !closure_tolerance_mm.is_finite() || gap > closure_tolerance_mm {
                        return Err(format!(
                            "Edge {} 标记为闭合，但两个端点相距 {:.6} mm，超过源拓扑容差 {:.6} mm。",
                            source.id.0, gap, closure_tolerance_mm,
                        ));
                    }
                    (first_index, first_index, first_point, first_point)
                } else {
                    let second_index = *vertex_indices.get(second)
                        .ok_or_else(|| format!("Edge {} 引用了不存在的 Vertex {}。", source.id.0, second.0))?;
                    let second_point = *vertex_points.get(second)
                        .ok_or_else(|| format!("Edge {} 的终点坐标不可用。", source.id.0))?;
                    (first_index, second_index, first_point, second_point)
                }
            }
            [] => {
                // A trimmed arc can be placed in 3D either from endpoint
                // vertices or from its native reference direction plus
                // parameter window. With neither, the phase is unknowable.
                let arc_phase_known = match &source.curve {
                    CurveGeometry::Circle { ref_dir: Some(_), .. } => true,
                    CurveGeometry::Circle { .. } | CurveGeometry::Ellipse { .. } => frames.curves.contains_key(&source.id),
                    _ => true,
                };
                if matches!(&source.curve, CurveGeometry::Circle { .. } | CurveGeometry::Ellipse { .. }) && !source.is_closed && !arc_phase_known {
                    return Err(format!("Edge {} 是非闭合圆弧，既没有端点 Vertex 也没有源参考方向，无法恢复圆弧相位。", source.id.0));
                }
                let first = synthetic_vertex;
                synthetic_vertex += 1;
                if source.is_closed {
                    let parameter = if matches!(&source.curve, CurveGeometry::Circle { ref_dir: None, .. }) && !frames.curves.contains_key(&source.id) { 0.0 } else { source.range.start };
                    let point = curve.value(parameter);
                    (first, first, point, point)
                } else {
                    let second = synthetic_vertex;
                    synthetic_vertex += 1;
                    (first, second, curve.value(source.range.start), curve.value(source.range.end))
                }
            }
            _ => return Err(format!("Edge {} 拥有超过两个端点，无法无损映射。", source.id.0)),
        };

        let mut same_sense = edge_same_sense(source.orientation, &curve, start, end)
            .map_err(|error| format!("Edge {}：{error}", source.id.0))?;
        // With a source-exact conic frame the native interval is authoritative.
        // Do not let endpoint inversion choose the complementary arc.
        if matches!(&curve, Curve::Circle{..}|Curve::Ellipse{..})
            && (frames.curves.contains_key(&source.id) || matches!(&source.curve,CurveGeometry::Circle{ref_dir:Some(_),..})) {
            same_sense=certify_conic_interval(&curve,source.range.start,source.range.end,
                start,end,same_sense,source.is_closed,(source.tolerance*scale).max(1.0e-6))
                .map_err(|e|format!("Edge {}：{e}",source.id.0))?;
        }
        if source.is_closed && matches!(&source.curve, CurveGeometry::BSpline(_)) {
            return Err(format!("Edge {} 是闭合 NURBS 边；当前 Haecceity 适配尚不能无损恢复其周期区间。", source.id.0));
        }
        let samples = sample_edge(&curve, start, end, same_sense, source.is_closed);
        if samples.iter().any(|point| point.iter().any(|value| !value.is_finite())) {
            return Err(format!("Edge {} 的曲线采样产生非有限坐标。", source.id.0));
        }
        edges.push(Edge::new(
            curve,
            start,
            end,
            (start_vertex, end_vertex),
            same_sense,
            samples,
        ));
    }

    let mut faces = Vec::with_capacity(brep.faces.len());
    let mut unsupported_pcurves = 0usize;
    for source in &brep.faces {
        let surface = convert_surface(&source.surface, scale, &mut diagnostics,
            frames.surfaces.get(&source.id), frames.cone_reference_radii.get(&source.id).copied())
            .map_err(|error| format!("Face {}：{error}", source.id.0))?;
        let loops = convert_face_loops(source, brep, &edge_indices, &coedges, &wires)?;
        let mut face = Face::new(surface, loops);
        face.reversed = match source.orientation {
            Orientation::Forward => false,
            Orientation::Reversed => true,
            _ => return Err(format!("Face {} 使用 Internal/External 方向，拒绝猜测法向。", source.id.0)),
        };

        // The pinned kernel exposes p-curves as sizing bounds, not arbitrary
        // exact UV curves. Supply all linear branches only when their coordinate
        // system and 3D endpoint correspondence are verified.
        if !source.edge_curves.is_empty() {
            match linear_pcurve_bounds(source,&face,&edges,&edge_indices,scale,
                frames.surfaces.contains_key(&source.id)) {
                Ok(bounds)=>face.pcurves=bounds,
                Err(reason)=>{
                    unsupported_pcurves+=source.edge_curves.len();
                    diagnostics.push(format!("Face {} UV bounds not attached: {reason}",source.id.0));
                }
            }
        }
        faces.push(face);
    }
    if unsupported_pcurves > 0 {
        diagnostics.push(format!(
            "{} 条源 p-curve 未直接挂接：缺少可证实的原始坐标系、完整线性分支或端点对应；Haecceity 使用 3D Edge 求 UV。",
            unsupported_pcurves,
        ));
    }

    let face_indices: HashMap<_, _> = brep.faces.iter().enumerate()
        .map(|(index, face)| (face.id, index)).collect();
    let mut solid_face_sets: Vec<Vec<usize>> = Vec::new();

    if !brep.solids.is_empty() {
        for solid in &brep.solids {
            let mut members = BTreeSet::new();
            for shell_id in &solid.shells {
                let shell = shells.get(shell_id)
                    .ok_or_else(|| format!("Solid {} 引用了不存在的 Shell {}。", solid.id.0, shell_id.0))?;
                if !shell.is_closed {
                    return Err(format!("Solid {} 引用了开放 Shell {}；拒绝把开放壳体当作闭合实体。", solid.id.0, shell_id.0));
                }
                for face_id in &shell.faces {
                    let index = *face_indices.get(face_id)
                        .ok_or_else(|| format!("Shell {} 引用了不存在的 Face {}。", shell_id.0, face_id.0))?;
                    members.insert(index);
                }
            }
            if !members.is_empty() {
                solid_face_sets.push(members.into_iter().collect());
            }
        }
    }

    // Some adapters preserve Regions before they can emit complete Solid records.
    // Use the Region shell membership only when no Solid membership was usable.
    if solid_face_sets.is_empty() && !brep.regions.is_empty() {
        for region in &brep.regions {
            let mut members = BTreeSet::new();
            for shell_id in std::iter::once(&region.outer_shell).chain(region.void_shells.iter()) {
                let shell = shells.get(shell_id)
                    .ok_or_else(|| format!("Region {} 引用了不存在的 Shell {}。", region.id.0, shell_id.0))?;
                if !shell.is_closed {
                    return Err(format!("Region {} 引用了开放 Shell {}；无法构造闭合加工特征识别实体。", region.id.0, shell_id.0));
                }
                for face_id in &shell.faces {
                    let index = *face_indices.get(face_id)
                        .ok_or_else(|| format!("Shell {} 引用了不存在的 Face {}。", shell_id.0, face_id.0))?;
                    members.insert(index);
                }
            }
            if !members.is_empty() {
                solid_face_sets.push(members.into_iter().collect());
            }
        }
    }

    if solid_face_sets.is_empty() && brep.shells.len() == 1 && brep.shells[0].is_closed {
        let shell = &brep.shells[0];
        let members = shell.faces.iter().map(|id| {
            face_indices.get(id).copied().ok_or_else(|| format!(
                "闭合 Shell {} 引用了不存在的 Face {}；拒绝丢弃缺失面后继续识别。",
                shell.id.0, id.0,
            ))
        }).collect::<Result<Vec<_>, _>>()?;
        if !members.is_empty() {
            solid_face_sets.push(members);
        }
    }

    if solid_face_sets.is_empty() {
        diagnostics.push("B-Rep 未提供可确认的闭合 Solid/Region；保留拓扑用于几何/拓扑分析，跳过加工特征识别。".into());
    }

    let mut solids = Vec::with_capacity(solid_face_sets.len());
    for (solid_index, members) in solid_face_sets.into_iter().enumerate() {
        for face_index in &members {
            if faces[*face_index].solid.replace(solid_index).is_some() {
                return Err(format!("Face {} 同时属于多个 Solid，拒绝猜测实体归属。", brep.faces[*face_index].id.0));
            }
        }
        solids.push(Solid::new(members));
    }

    Ok(BuiltPart {
        part: Part::new(faces, edges, solids),
        diagnostics,
    })
}

fn convert_face_loops(
    face: &BRepFace,
    brep: &BRepTopology,
    edge_indices: &HashMap<TopologyId, usize>,
    coedges: &HashMap<TopologyId, &BRepCoedge>,
    wires: &HashMap<TopologyId, &BRepWire>,
) -> Result<Vec<Loop>, String> {
    let mut explicit: Vec<&BRepLoop> = brep.loops.iter().filter(|item| item.face == face.id).collect();
    explicit.sort_by_key(|boundary| boundary.role != cad_ir::topology::WireRole::Outer);
    let mut result = Vec::new();

    if !explicit.is_empty() {
        for boundary in explicit {
            let mut uses = Vec::with_capacity(boundary.coedges.len());
            for coedge_id in &boundary.coedges {
                let coedge = coedges.get(coedge_id)
                    .ok_or_else(|| format!("Loop {} 引用了不存在的 Coedge {}。", boundary.id.0, coedge_id.0))?;
                uses.push((
                    *edge_indices.get(&coedge.edge)
                        .ok_or_else(|| format!("Coedge {} 引用了不存在的 Edge {}。", coedge.id.0, coedge.edge.0))?,
                    orientation_forward(coedge.orientation)?,
                ));
            }
            if uses.is_empty() {
                return Err(format!("Loop {} 没有任何有效 Coedge；拒绝把缺失边界当作完整轮廓。", boundary.id.0));
            }
            result.push(Loop::new(uses));
        }
    } else {
        for wire_id in &face.wires {
            let wire = wires.get(wire_id)
                .ok_or_else(|| format!("Face {} 引用了不存在的 Wire {}。", face.id.0, wire_id.0))?;
            let mut uses = Vec::new();
            if !wire.edge_uses.is_empty() {
                for edge_use in &wire.edge_uses {
                    uses.push((
                        *edge_indices.get(&edge_use.edge)
                            .ok_or_else(|| format!("Wire {} 引用了不存在的 Edge {}。", wire.id.0, edge_use.edge.0))?,
                        orientation_forward(edge_use.orientation)?,
                    ));
                }
            } else {
                for edge_id in &wire.edges {
                    let edge = brep.edges.iter().find(|item| item.id == *edge_id)
                        .ok_or_else(|| format!("Wire {} 引用了不存在的 Edge {}。", wire.id.0, edge_id.0))?;
                    uses.push((
                        *edge_indices.get(edge_id)
                            .ok_or_else(|| format!("Edge {} 未建立索引。", edge_id.0))?,
                        orientation_forward(edge.orientation)?,
                    ));
                }
            }
            if uses.is_empty() {
                return Err(format!("Wire {} 没有任何有效 EdgeUse；拒绝把缺失边界当作完整轮廓。", wire.id.0));
            }
            result.push(Loop::new(uses));
        }
    }

    if result.is_empty() {
        return Err(format!("Face {} 没有可供识别的闭合边界环。", face.id.0));
    }
    Ok(result)
}

fn edge_same_sense(
    orientation: Orientation,
    curve: &Curve,
    start: [f64; 3],
    end: [f64; 3],
) -> Result<bool, String> {
    let fallback = match orientation {
        Orientation::Forward => true,
        Orientation::Reversed => false,
        _ => return Err("边方向不是 Forward/Reversed。".into()),
    };
    // For non-periodic curves, derive traversal sense from the actual endpoint
    // parameters. Periodic circles need the source orientation to disambiguate
    // which of the two possible arcs is intended.
    if matches!(curve, Curve::Circle { .. } | Curve::Ellipse { .. }) {
        return Ok(fallback);
    }
    let a = curve.parameter(start);
    let b = curve.parameter(end);
    if a.is_finite() && b.is_finite() && (a - b).abs() > 1.0e-10 {
        Ok(b > a)
    } else {
        Ok(fallback)
    }
}

fn orientation_forward(orientation: Orientation) -> Result<bool, String> {
    match orientation {
        Orientation::Forward => Ok(true),
        Orientation::Reversed => Ok(false),
        _ => Err("拓扑边界使用了 Internal/External 方向，不能无损映射。".into()),
    }
}

fn convert_surface(
    source: &SurfaceGeometry,
    scale: f64,
    diagnostics: &mut Vec<String>,
    source_frame: Option<&ParameterFrame3>,
    cone_radius: Option<f64>,
) -> Result<Surface, String> {
    Ok(match source {
        SurfaceGeometry::Plane { origin, normal } => {
            Surface::Plane { frame: analytic_frame(scale_point(*origin,scale),normal.0,source_frame)? }
        }
        SurfaceGeometry::Cylinder { origin, axis, radius } => Surface::Cylinder {
            frame: analytic_frame(scale_point(*origin,scale),axis.0,source_frame)?,
            radius: radius * scale,
        },
        SurfaceGeometry::Cone { origin, axis, semi_angle } => match cone_radius {
            Some(radius) if radius.is_finite() && radius>=0.0 && (radius*scale).is_finite() =>
                Surface::Cone { frame:analytic_frame(scale_point(*origin,scale),axis.0,source_frame)?,
                    radius:radius*scale, semi_angle:*semi_angle },
            _=>{
                diagnostics.push("圆锥面缺少源参考半径，保留为不透明曲面。".into());
                Surface::Other { kind: "CAD-IR cone without reference radius" }
            }
        },
        SurfaceGeometry::Sphere { center, radius } => Surface::Sphere {
            frame: analytic_frame(scale_point(*center,scale),source_frame.map_or([0.,0.,1.],|f|f.z.0),source_frame)?,
            radius: radius * scale,
        },
        SurfaceGeometry::Torus { center, axis, major_radius, minor_radius } => Surface::Torus {
            frame: analytic_frame(scale_point(*center,scale),axis.0,source_frame)?,
            major: major_radius * scale,
            minor: minor_radius * scale,
        },
        SurfaceGeometry::BSpline(spline) if spline.u_periodic || spline.v_periodic => {
            diagnostics.push("周期 NURBS 曲面暂以不透明曲面保留；周期参数域尚未无损映射到 Haecceity。".into());
            Surface::Other { kind: "periodic CAD-IR NURBS surface" }
        }
        SurfaceGeometry::BSpline(spline) => {
            let knots_u = expand_knots(&spline.u_knots, &spline.u_multiplicities)?;
            let knots_v = expand_knots(&spline.v_knots, &spline.v_multiplicities)?;
            let control_points = spline.control_points.iter().map(|row| {
                row.iter().map(|point| scale_point(*point, scale)).collect::<Vec<_>>()
            }).collect::<Vec<_>>();
            let rows = control_points.len();
            let columns = control_points.first().map_or(0, Vec::len);
            let weights = if spline.weights.is_empty() {
                vec![vec![1.0; columns]; rows]
            } else {
                spline.weights.clone()
            };
            let surface = NurbsSurface::new(
                spline.u_degree as usize,
                spline.v_degree as usize,
                control_points,
                weights,
                knots_u,
                knots_v,
            ).ok_or_else(|| "NURBS 曲面数据无法无损转换为 Quiddity 曲面。".to_string())?;
            Surface::Freeform { kind: "BSpline", surface: Box::new(surface) }
        }
        SurfaceGeometry::Other { type_name } => {
            diagnostics.push(format!("曲面类型 '{}' 作为不透明曲面传递，相关加工特征可能无法识别。", type_name));
            Surface::Other { kind: "CAD-IR other surface" }
        }
    })
}

fn convert_curve(source: &CurveGeometry, scale: f64, source_frame:Option<&ParameterFrame3>) -> Result<Curve, String> {
    Ok(match source {
        CurveGeometry::Line { origin, direction } => Curve::Line {
            origin: scale_point(*origin, scale),
            dir: scale_vector(direction.0, scale),
        },
        CurveGeometry::Circle { center, axis, radius, ref_dir } => Curve::Circle {
            frame: match (source_frame,ref_dir) {
                (Some(f),Some(direction))=>{
                    let x=geom::unit(direction.0).ok_or("invalid circle reference direction")?;
                    if geom::dist(x,f.x.0)>1e-6 {return Err("circle reference direction conflicts with source frame".into());}
                    analytic_frame(scale_point(*center,scale),axis.0,Some(f))?
                }
                (Some(f),None)=>analytic_frame(scale_point(*center,scale),axis.0,Some(f))?,
                (None,Some(direction))=>frame_for_axis_with_ref(scale_point(*center,scale),axis.0,direction.0)?,
                (None,None)=>frame_for_axis(scale_point(*center,scale),axis.0)?,
            },
            radius: radius * scale,
        },
        CurveGeometry::Ellipse { center,axis,major_radius,minor_radius } => {
            let frame=source_frame.ok_or("椭圆缺少源主轴参考方向")?;
            Curve::Ellipse{frame:analytic_frame(scale_point(*center,scale),axis.0,Some(frame))?,
                major:major_radius*scale,minor:minor_radius*scale}
        }
        CurveGeometry::BSpline(spline) if spline.periodic => {
            return Err("周期 NURBS 边曲线尚不能无损映射到 Haecceity；该 B-Rep 的加工识别已跳过。".into());
        }
        CurveGeometry::BSpline(spline) => {
            let knots = expand_knots(&spline.knots, &spline.multiplicities)?;
            let control_points = spline.control_points.iter()
                .map(|point| scale_point(*point, scale)).collect::<Vec<_>>();
            let weights = if spline.weights.is_empty() {
                vec![1.0; control_points.len()]
            } else {
                spline.weights.clone()
            };
            let curve = NurbsCurve::new(
                spline.degree as usize,
                control_points,
                weights,
                knots,
            ).ok_or_else(|| "NURBS 曲线数据无法无损转换为 Quiddity 曲线。".to_string())?;
            Curve::Nurbs(curve)
        }
        CurveGeometry::Other { type_name } => {
            return Err(format!("不支持的三维边曲线类型：{type_name}。为避免错误识别，不用直线近似替代。"));
        }
    })
}

fn expand_knots(knots: &[f64], multiplicities: &[u32]) -> Result<Vec<f64>, String> {
    if knots.is_empty() || knots.len() != multiplicities.len() {
        return Err("NURBS 节点和重数数组不匹配。".into());
    }
    let mut expanded = Vec::new();
    for (knot, multiplicity) in knots.iter().zip(multiplicities) {
        if !knot.is_finite() || *multiplicity == 0 {
            return Err("NURBS 节点包含非有限值或零重数。".into());
        }
        let count = usize::try_from(*multiplicity)
            .map_err(|_| "NURBS 节点重数超出平台范围。".to_string())?;
        expanded.extend(std::iter::repeat(*knot).take(count));
    }
    if expanded.windows(2).any(|pair| pair[0] > pair[1]) {
        return Err("NURBS 节点没有按非递减顺序排列。".into());
    }
    Ok(expanded)
}

/// Raw frames use the exact native x/z directions and a right-handed y axis.
fn analytic_frame(origin:[f64;3],axis:[f64;3],source:Option<&ParameterFrame3>)->Result<Frame,String>{
    match source {
        Some(f) if f.is_valid()=>Ok(Frame::new(origin,f.x.0,geom::cross(f.z.0,f.x.0),f.z.0)),
        Some(_)=>Err("invalid source parameter frame".into()),
        None=>frame_for_axis(origin,axis),
    }
}

/// Certify the source trim before handing it to the original endpoint-based kernel.
fn certify_conic_interval(curve:&Curve,lo:f64,hi:f64,start:[f64;3],end:[f64;3],
    fallback:bool,closed:bool,tol:f64)->Result<bool,String>{
    let span=hi-lo;
    if !tol.is_finite() || span<=0.0 || span>std::f64::consts::TAU+1e-8 {
        return Err("invalid conic trim interval".into());
    }
    let a=curve.value(lo);let b=curve.value(hi);
    let forward=geom::dist(a,start)<=tol && geom::dist(b,end)<=tol;
    let reversed=geom::dist(a,end)<=tol && geom::dist(b,start)<=tol;
    let sense=match (forward,reversed) {(true,false)=>true,(false,true)=>false,(true,true)=>fallback,
        _=>return Err("conic source endpoints disagree with native interval".into())};
    if closed && (span-std::f64::consts::TAU).abs()>1e-8 {
        return Err("closed conic is not one complete native turn".into());
    }
    let (t0,t1)=quiddity::kernel::sampling::edge_interval(curve,start,end,sense,closed);
    if !t0.is_finite() || !t1.is_finite() || ((t1-t0).abs()-span).abs()>1e-6 {
        return Err("Haecceity conic interval disagrees with source trim".into());
    }
    Ok(sense)
}

/// Only exact degree-one UV bounds, with full face coverage. Pcurve::Poles
/// represents the bounding control polygon; a straight segment has two poles.
fn linear_pcurve_bounds(source:&BRepFace,face:&Face,edges:&[Edge],
    indices:&HashMap<TopologyId,usize>,scale:f64,has_frame:bool)->Result<Vec<(usize,Pcurve)>,String>{
    if !has_frame {return Err("no source UV frame".into());}
    let factor=match &source.surface {
        SurfaceGeometry::Plane{..}=>[scale,scale],
        SurfaceGeometry::Cylinder{..}|SurfaceGeometry::Cone{..}=>[1.,scale],
        SurfaceGeometry::Sphere{..}|SurfaceGeometry::Torus{..}=>[1.,1.],
        _=>return Err("unsupported UV carrier".into()),
    };
    let expected:BTreeSet<_>=face.loops.iter().flat_map(|l|l.edges.iter().map(|(i,_)|*i)).collect();
    let mut seen=BTreeSet::new();
    let mut bounds=Vec::new();
    for p in &source.edge_curves {
        let Curve2D::Line{..}=&p.curve else{return Err("nonlinear p-curve".into());};
        let i=*indices.get(&p.edge).ok_or("p-curve edge outside source domain")?;
        if !expected.contains(&i){return Err("p-curve edge not used by face".into());}
        let edge=&edges[i];
        let uv=|t| p.curve.point_at_parameter(t).map(|q|(q.0[0]*factor[0],q.0[1]*factor[1]));
        let a=uv(p.range.start).ok_or("invalid UV start")?;
        let b=uv(p.range.end).ok_or("invalid UV end")?;
        let pa=face.surface.value(a.0,a.1);let pb=face.surface.value(b.0,b.1);
        let tol=(source.tolerance*scale).max(1.0e-6);
        let near=|p,q|geom::dist(p,q)<=tol;
        if !(near(pa,edge.start)&&near(pb,edge.end)||near(pa,edge.end)&&near(pb,edge.start)){
            return Err("p-curve endpoint correspondence failed".into());
        }
        let direct=near(pa,edge.start)&&near(pb,edge.end);
        let (lo,hi)=quiddity::kernel::sampling::edge_interval(&edge.curve,edge.start,edge.end,
            edge.same_sense,edge.vertices.0==edge.vertices.1);
        for f in [0.25,0.5,0.75] {
            let q=uv(p.range.start+(p.range.end-p.range.start)*f).ok_or("invalid UV interior")?;
            let t=if direct {lo+(hi-lo)*f}else{hi+(lo-hi)*f};
            if !near(face.surface.value(q.0,q.1),edge.curve.value(t)){
                return Err("p-curve interior correspondence failed".into());
            }
        }
        seen.insert(i);
        bounds.push((i,Pcurve::Poles(vec![a,b])));
    }
    // Require all loop uses, including repeated periodic seam branches.
    let mut uses=BTreeMap::<usize,usize>::new();
    for (i,_) in face.loops.iter().flat_map(|l|l.edges.iter()) {*uses.entry(*i).or_default()+=1;}
    let mut mapped=BTreeMap::<usize,usize>::new();
    for (i,_) in &bounds {*mapped.entry(*i).or_default()+=1;}
    if seen!=expected || uses.iter().any(|(i,n)|mapped.get(i).copied().unwrap_or(0)<*n) {
        return Err("incomplete face UV coverage".into());
    }
    Ok(bounds)
}

fn frame_for_axis(origin: [f64; 3], axis: [f64; 3]) -> Result<Frame, String> {
    let z = geom::unit(axis).ok_or_else(|| "曲面/曲线轴向量无效。".to_string())?;
    let x = geom::default_x_axis(z);
    let y = geom::unit(geom::cross(z, x))
        .ok_or_else(|| "无法构造右手局部坐标系。".to_string())?;
    Ok(Frame::new(origin, x, y, z))
}

fn frame_for_axis_with_ref(
    origin: [f64; 3],
    axis: [f64; 3],
    ref_dir: [f64; 3],
) -> Result<Frame, String> {
    let z = geom::unit(axis).ok_or_else(|| "曲面/曲线轴向量无效。".to_string())?;
    let dot = ref_dir[0] * z[0] + ref_dir[1] * z[1] + ref_dir[2] * z[2];
    let projected = [
        ref_dir[0] - dot * z[0],
        ref_dir[1] - dot * z[1],
        ref_dir[2] - dot * z[2],
    ];
    let x = geom::unit(projected).ok_or("参考方向与轴平行或无效")?;
    let y = geom::unit(geom::cross(z, x))
        .ok_or_else(|| "无法构造右手局部坐标系。".to_string())?;
    Ok(Frame::new(origin, x, y, z))
}

fn scale_point(point: Point3, scale: f64) -> [f64; 3] {
    [point.0[0] * scale, point.0[1] * scale, point.0[2] * scale]
}

fn scale_vector(vector: [f64; 3], scale: f64) -> [f64; 3] {
    [vector[0] * scale, vector[1] * scale, vector[2] * scale]
}

#[cfg(test)]
mod tests {
    use super::*;


    #[test]
    fn source_cone_radius_and_frame_reach_original_surface() {
        use cad_ir::topology::{Direction3,ParameterFrame3};
        let frame=ParameterFrame3{x:Direction3([0.,1.,0.]),z:Direction3([0.,0.,1.])};
        let source=SurfaceGeometry::Cone{origin:Point3([1.,2.,3.]),axis:frame.z,semi_angle:0.3};
        let mut diagnostics=Vec::new();
        let surface=convert_surface(&source,10.,&mut diagnostics,Some(&frame),Some(2.)).unwrap();
        assert!(matches!(&surface,Surface::Cone{radius,..} if (*radius-20.).abs()<1e-9));
        assert!(geom::dist(surface.value(0.,0.),[10.,40.,30.])<1e-9);
        assert!(matches!(convert_surface(&source,10.,&mut diagnostics,Some(&frame),None).unwrap(),Surface::Other{..}));
    }

    #[test]
    fn rotated_ellipse_uses_source_major_axis_and_trim() {
        use cad_ir::topology::{Direction3,ParameterFrame3};
        let frame=ParameterFrame3{x:Direction3([0.,1.,0.]),z:Direction3([0.,0.,1.])};
        let source=CurveGeometry::Ellipse{center:Point3([0.,0.,0.]),axis:frame.z,major_radius:5.,minor_radius:2.};
        assert!(convert_curve(&source,1.,None).is_err());
        let curve=convert_curve(&source,1.,Some(&frame)).unwrap();
        let a=curve.value(0.);let b=curve.value(std::f64::consts::FRAC_PI_2);
        assert!(geom::dist(a,[0.,5.,0.])<1e-9);
        assert!(geom::dist(b,[-2.,0.,0.])<1e-9);
        assert!(certify_conic_interval(&curve,0.,std::f64::consts::FRAC_PI_2,a,b,true,false,1e-6).unwrap());
        assert!(!certify_conic_interval(&curve,0.,std::f64::consts::FRAC_PI_2,b,a,true,false,1e-6).unwrap());
        assert!(certify_conic_interval(&curve,0.,std::f64::consts::PI,a,b,true,false,1e-6).is_err());
    }

    #[test]
    fn quiddity_support_records_are_not_published_as_machining_features() {
        assert_eq!(
            quiddity_record_role("step_levels", &serde_json::json!({})),
            QuiddityRecordRole::SupportingEvidence,
        );
        assert_eq!(
            quiddity_record_role("risers", &serde_json::json!({})),
            QuiddityRecordRole::SupportingEvidence,
        );
        assert_eq!(
            quiddity_record_role("repeating_radial_profiles", &serde_json::json!({})),
            QuiddityRecordRole::SupportingEvidence,
        );
        assert_eq!(
            quiddity_record_role("holes", &serde_json::json!({})),
            QuiddityRecordRole::Feature,
        );
        assert_eq!(
            quiddity_record_role("section_recesses", &serde_json::json!({"reason": "ambiguous"})),
            QuiddityRecordRole::Refusal,
        );
        assert_eq!(
            quiddity_record_role("interior_voids", &serde_json::json!({"reason": "ambiguous"})),
            QuiddityRecordRole::Refusal,
        );
        assert_eq!(
            quiddity_record_role("future_family", &serde_json::json!({})),
            QuiddityRecordRole::Unknown,
        );
    }

    #[test]
    fn pinned_quiddity_physical_family_registry_is_fully_classified() {
        const FAMILIES: &[&str] = &[
            "countersinks", "holes", "double_d_bores", "bosses", "polygonal_bosses",
            "polygonal_stock", "channels", "slots", "rectangular_blind_slots",
            "round_bottom_blind_slots", "grooves", "flats", "pockets",
            "prismatic_pockets", "edge_open_circular_pockets",
            "edge_open_prismatic_recesses", "section_recesses", "pads",
            "repeating_radial_profiles", "circular_face_patterns", "turned_steps",
            "step_levels", "risers", "chamfers", "oriented_chamfers", "angled_steps",
            "paired_ramp_steps", "gusset_ribs", "through_steps", "internal_bevels",
            "local_steps", "oblique_through_steps", "polygonal_oblique_through_steps",
            "circular_blind_steps", "passages", "oriented_slots", "blends", "fillets",
            "plates", "turned_bodies", "thin_wall_bodies", "interior_voids",
            "freeform_surfaces", "sheet_metal_bodies", "modelled_threads", "helical_springs",
        ];
        for family in FAMILIES {
            let role = quiddity_record_role(family, &serde_json::json!({}));
            assert_ne!(role, QuiddityRecordRole::Unknown, "unclassified Quiddity family: {family}");
            assert_ne!(family_label(family), *family, "missing UI label for family: {family}");
        }
        for family in ["step_levels", "risers", "repeating_radial_profiles"] {
            assert_eq!(quiddity_record_role(family, &serde_json::json!({})), QuiddityRecordRole::SupportingEvidence);
        }
    }

    #[test]
    fn composition_members_keep_their_actual_semantic_kind() {
        assert_eq!(member_relation_kind("hole_patterns"), Some(FeatureRelationKind::PatternMember));
        assert_eq!(member_relation_kind("fillet_chains"), Some(FeatureRelationKind::FilletChainMember));
        assert_eq!(member_relation_kind("fillet_groups"), Some(FeatureRelationKind::FilletGroupMember));
        assert_eq!(member_relation_kind("holes"), None);
    }

    #[test]
    fn family_groups_match_the_ribbon_categories() {
        assert_eq!(FeatureCategory::from_family("holes"), FeatureCategory::Holes);
        assert_eq!(FeatureCategory::from_family("turned_bodies"), FeatureCategory::Shafts);
        assert_eq!(FeatureCategory::from_family("slots"), FeatureCategory::Slots);
        assert_eq!(FeatureCategory::from_family("pockets"), FeatureCategory::Pockets);
        assert_eq!(FeatureCategory::from_family("chamfers"), FeatureCategory::EdgeTreatments);
        assert_eq!(FeatureCategory::from_family("hole_patterns"), FeatureCategory::Patterns);
        assert_eq!(FeatureCategory::from_family("circular_face_patterns"), FeatureCategory::Patterns);
        assert_eq!(FeatureCategory::from_family("section_recesses"), FeatureCategory::Pockets);
        assert_eq!(FeatureCategory::from_family("v_channels"), FeatureCategory::Slots);
        assert_eq!(family_label("cylindrical_passages"), "通道/贯穿通路");
    }

    #[test]
    fn knot_expansion_preserves_multiplicity_and_rejects_invalid_data() {
        assert_eq!(expand_knots(&[0.0, 1.0], &[2, 2]).unwrap(), vec![0.0, 0.0, 1.0, 1.0]);
        assert!(expand_knots(&[0.0, 1.0], &[2]).is_err());
        assert!(expand_knots(&[0.0, 1.0], &[2, 0]).is_err());
    }

    fn empty_recognized_feature(family: &str, parameters: Value) -> RecognizedFeature {
        RecognizedFeature {
            evidence_index: 0,
            native_recognition_id: None,
            native_recognition_member_ids: Vec::new(),
            family_record_index: 0,
            family: family.into(),
            category: FeatureCategory::from_family(family),
            parameters,
            defining_face_indices: Vec::new(),
            constituent_face_indices: Vec::new(),
            host_face_indices: Vec::new(),
            instance_face_group_indices: Vec::new(),
            defining_faces: Vec::new(),
            constituent_faces: Vec::new(),
            host_faces: Vec::new(),
            instance_face_groups: Vec::new(),
            defining_edge_indices: Vec::new(),
            defining_edges: Vec::new(),
            geometry_tolerance_mm: 1.0e-3,
            boundary_edges: Vec::new(),
            boundary_chains: Vec::new(),
            native_member_evidence_indices: Vec::new(),
            relations: Vec::new(),
        }
    }

    #[test]
    fn supplemental_native_records_preserve_identity_and_refuse_unproved_or_missing_members() {
        use quiddity::recognition::Record;
        use quiddity::features::evidence::EvidenceStatus;
        let solid = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::new(2.,3.,4.));
        let snapshot = crate::step_snapshot::extract(&solid).expect("native snapshot");
        let brep = &snapshot.brep;
        let record = |id: &str, family: &str, ty: &str, faces: Vec<usize>| {
            let mut r=Record::new(id.into(),family.into(),ty.into(),faces.clone(),serde_json::Map::new());
            r.constituent_faces=faces; r.evidence_status=EvidenceStatus::Verified; r
        };
        let mut original=vec![
            record("tapers/0","tapers","Taper",vec![0]),
            record("round_grooves/0","round_grooves","RoundGroove",vec![1]),
            record("section_recesses/0","section_recesses","SectionRecess",vec![2]),
            record("section_recesses/1","section_recesses","SectionRecess",vec![3]),
            record("section_recess_patterns/0","section_recess_patterns","SectionRecessArray",vec![2,3]),
            record("slot_patterns/0","slot_patterns","SlotArray",vec![4]),
        ];
        original[1].evidence_status=EvidenceStatus::Unproved;
        original[4].members=vec!["section_recesses/1".into(),"section_recesses/0".into()];
        original[4].parameters.insert("members".into(),serde_json::json!([1,0]));
        original[5].members=vec!["slots/99".into()];
        original[5].parameters.insert("slots".into(),serde_json::json!([{}]));
        let mut mapped=BRepRecognition::default();
        for index in [2,3] {
            let mut f=empty_recognized_feature("section_recesses",serde_json::json!({}));
            f.evidence_index=index; f.defining_face_indices=vec![index]; f.constituent_face_indices=vec![index];
            mapped.features.push(f);
        }
        let report=append_verified_native_records(&original,brep,brep.edges.len(),1.0,6,&mut mapped);
        assert_eq!(mapped.features.len(),4);
        let taper=&mapped.features[2];
        assert_eq!(taper.native_recognition_id.as_deref(),Some("tapers/0"));
        assert_eq!(taper.defining_faces,vec![brep.faces[0].id]);
        assert_eq!(taper.evidence_index,6);
        let pattern=&mapped.features[3];
        assert_eq!(pattern.native_recognition_member_ids,vec!["section_recesses/1".to_string(),"section_recesses/0".to_string()]);
        assert_eq!(pattern.instance_face_groups,vec![vec![brep.faces[3].id],vec![brep.faces[2].id]]);
        assert_eq!(pattern.relations[0].related_feature_indices,vec![1,0]);
        assert_eq!(mapped.features[0].relations[0].related_feature_indices,vec![3]);
        assert_eq!(report["families"]["round_grooves"]["native_unproved_or_refused"],1);
        assert_eq!(report["families"]["slot_patterns"]["adapter_refused"],1);
        assert_eq!(report["complete"],false);
    }

    #[test]
    fn native_verified_pocket_pattern_survives_without_separate_evidence_rows() {
        use quiddity::recognition::Record;
        use quiddity::features::evidence::EvidenceStatus;
        let solid=cadrum::Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::new(2.,3.,4.));
        let snapshot=crate::step_snapshot::extract(&solid).expect("native snapshot");
        let brep=&snapshot.brep;
        let make=|id:&str,family:&str,ty:&str,faces:Vec<usize>| {
            let mut r=Record::new(id.into(),family.into(),ty.into(),faces.clone(),serde_json::Map::new());
            r.constituent_faces=faces; r.evidence_status=EvidenceStatus::Verified; r
        };
        let first=make("pockets/0","pockets","Pocket",vec![0]);
        let second=make("pockets/1","pockets","Pocket",vec![1]);
        let mut pattern=make("pocket_patterns/0","pocket_patterns","PocketArray",vec![0,1]);
        pattern.members=vec![second.id.clone(),first.id.clone()];
        pattern.parameters.insert("pockets".into(),serde_json::json!([{},{}]));
        let mut mapped=BRepRecognition::default();
        let report=append_verified_native_records(&[first,second,pattern],brep,brep.edges.len(),1.,0,&mut mapped);
        assert_eq!(report["complete"],true);
        assert_eq!(mapped.features.len(),1);
        assert_eq!(mapped.features[0].instance_face_groups,vec![vec![brep.faces[1].id],vec![brep.faces[0].id]]);
        assert_eq!(mapped.features[0].native_recognition_member_ids,vec!["pockets/1".to_string(),"pockets/0".to_string()]);
        assert!(mapped.features[0].relations.is_empty());
        assert_eq!(report["unlinked_ui_members"].as_array().unwrap().len(),2);
    }

    #[test]
    fn native_member_audit_checks_order_and_reciprocal_links() {
        let mut first = empty_recognized_feature("holes", serde_json::json!({}));
        first.evidence_index = 1;
        let mut second = empty_recognized_feature("holes", serde_json::json!({}));
        second.evidence_index = 3;
        let mut pattern = empty_recognized_feature("hole_patterns", serde_json::json!({}));
        pattern.evidence_index = 5;
        pattern.native_member_evidence_indices = vec![3,1];
        let relation = |indices| FeatureRelation { kind:FeatureRelationKind::PatternMember,
            related_feature_indices:indices, detail:String::new() };
        first.relations.push(relation(vec![2]));
        second.relations.push(relation(vec![2]));
        pattern.relations.push(relation(vec![1,0]));
        let mut features = vec![first,second,pattern];
        assert!(verify_native_member_links(&features,6).is_ok());
        features[2].relations[0].related_feature_indices.reverse();
        assert!(verify_native_member_links(&features,6).is_err());
        features[2].relations[0].related_feature_indices.reverse();
        features[0].relations.clear();
        assert!(verify_native_member_links(&features,6).is_err());
    }

    #[test]
    fn native_reference_reports_missing_unproved_and_parameter_differences() {
        use quiddity::features::evidence::EvidenceStatus;
        use quiddity::recognition::Record;
        let mut r = Record::new("holes/0".into(), "holes".into(), "HoleRecord".into(),
            vec![2], serde_json::json!({"diameter":8.0}).as_object().unwrap().clone());
        r.constituent_faces = vec![2,3];
        r.evidence_status = EvidenceStatus::Verified;
        let mut f = empty_recognized_feature("holes", serde_json::json!({"diameter":9.0}));
        f.defining_face_indices = vec![2];
        f.constituent_face_indices = vec![3,2];
        let mut missing = Record::new("tapers/0".into(), "tapers".into(), "Taper".into(),
            vec![4], serde_json::Map::new());
        missing.evidence_status = EvidenceStatus::Verified;
        let unproved = Record::new("holes/1".into(), "holes".into(), "HoleRecord".into(),
            vec![8], serde_json::Map::new());
        let report = compare_native_reference_records(&[r,missing,unproved], &[f]);
        assert_eq!(report["exact_verified_record_parity"], false);
        assert_eq!(report["families"]["holes"]["exact_constituent_matches"], 1);
        assert_eq!(report["families"]["holes"]["exact_parameter_matches"], 0);
        assert_eq!(report["families"]["holes"]["native_unproved"], 1);
        assert_eq!(report["families"]["tapers"]["native_verified"], 1);
        assert_eq!(report["families"]["tapers"]["drafton_accepted"], 0);
    }

    #[test]
    fn hole_annotations_generate_view_aware_center_marks_and_callout() {
        let mut hole = empty_recognized_feature("holes", serde_json::json!({
            "axis": [0.0, 0.0, 1.0],
            "location": {"value": [10.0, 20.0, 30.0], "frame": null},
            "diameter": 8.0,
            "depth": 20.0
        }));
        hole.defining_faces.push(TopologyId(501));
        let views = vec![ProjectionView::Front, ProjectionView::Top];
        let annotations = build_drawing_annotation_candidates(&[hole], &views);
        let front_centerline = annotations.iter().find(|item| {
            item.view == ProjectionView::Front && item.kind == DrawingAnnotationKind::HoleCenterline
        }).unwrap();
        let top_centerline = annotations.iter().find(|item| {
            item.view == ProjectionView::Top && item.kind == DrawingAnnotationKind::HoleCenterline
        }).unwrap();
        let callout = annotations.iter().find(|item| item.kind == DrawingAnnotationKind::HoleCallout).unwrap();
        assert_eq!(front_centerline.geometry.len(), 2);
        assert_eq!(top_centerline.geometry.len(), 4);
        assert!(callout.text.contains("⌀8"));
        assert!(callout.text.contains("孔底未确认"));
        assert!(!callout.text.contains("深20"));
        assert_eq!(callout.source, ProjectionSource::Face(TopologyId(501)));
    }

    #[test]
    fn turned_step_annotation_reads_placed_profile_station_and_axis() {
        let mut step = empty_recognized_feature("turned_steps", serde_json::json!({
            "profile": {
                "axis": "z",
                "axis_origin": {"value": [0.0, 0.0, 0.0], "frame": null}
            },
            "diameter": 12.0,
            "lo": {"value": 5.0, "frame": null},
            "hi": {"value": 15.0, "frame": null}
        }));
        step.defining_faces.push(TopologyId(701));
        let annotations = build_drawing_annotation_candidates(&[step], &[ProjectionView::Front]);
        let diameter = annotations.iter().find(|item| item.kind == DrawingAnnotationKind::StepDiameter).unwrap();
        assert_eq!(diameter.text, "⌀12");
        assert_eq!(diameter.source, ProjectionSource::Face(TopologyId(701)));
    }

    #[test]
    fn accepted_hole_pattern_creates_a_member_linked_callout() {
        let mut first = empty_recognized_feature("holes", serde_json::json!({
            "axis": [0.0, 0.0, 1.0], "location": {"value": [0.0, 0.0, 0.0], "frame": null},
            "diameter": 6.0, "depth": 10.0
        }));
        first.defining_faces.push(TopologyId(601));
        let mut second = empty_recognized_feature("holes", serde_json::json!({
            "axis": [0.0, 0.0, 1.0], "location": {"value": [20.0, 0.0, 0.0], "frame": null},
            "diameter": 6.0, "depth": 10.0
        }));
        second.defining_faces.push(TopologyId(602));
        let mut pattern = empty_recognized_feature("hole_patterns", serde_json::json!({}));
        pattern.relations.push(FeatureRelation {
            kind: FeatureRelationKind::PatternMember,
            related_feature_indices: vec![0, 1],
            detail: "accepted pattern membership".into(),
        });
        let features = vec![first, second, pattern];
        let annotations = build_drawing_annotation_candidates(&features, &[ProjectionView::Top]);
        let callout = annotations.iter().find(|item| item.kind == DrawingAnnotationKind::HolePatternCallout).unwrap();
        assert_eq!(callout.text, "2×⌀6");
        assert_eq!(callout.source, ProjectionSource::Face(TopologyId(601)));
    }



    #[test]
    fn edge_index_parsing_is_atomic_and_rejects_invalid_members() {
        assert_eq!(
            parse_edge_indices(&serde_json::json!({"edges": [0, 2]})).unwrap(),
            vec![0, 2],
        );
        assert!(parse_edge_indices(&serde_json::json!({"edges": [0, -1, 2]})).is_err());
        assert!(parse_edge_indices(&serde_json::json!({"edges": [0, "1"]})).is_err());
        assert!(parse_edge_indices(&serde_json::json!({"edges": "0,1"})).is_err());
        assert!(parse_edge_indices(&serde_json::json!({})).unwrap().is_empty());
    }

    #[test]
    fn face_index_mapping_fails_closed_instead_of_silently_dropping_ids() {
        let ids = [TopologyId(10), TopologyId(11)];
        assert_eq!(map_face_indices(&[1], &ids).unwrap(), vec![TopologyId(11)]);
        assert!(map_face_indices(&[2], &ids).is_err());
    }


    fn two_edge_transition_brep(second_direction: [f64; 3]) -> BRepTopology {
        use cad_ir::topology::{
            BRepEdge, BRepFace, BRepVertex, Direction3, ParameterRange, WireRole,
        };
        let face_id = TopologyId(10);
        let wire_id = TopologyId(20);
        let v1 = TopologyId(1);
        let v2 = TopologyId(2);
        let v3 = TopologyId(3);
        let e1 = TopologyId(4);
        let e2 = TopologyId(5);
        BRepTopology {
            vertices: vec![
                BRepVertex { id: v1, point: Point3([0.0, 0.0, 0.0]), tolerance: 1.0e-7 },
                BRepVertex { id: v2, point: Point3([1.0, 0.0, 0.0]), tolerance: 1.0e-7 },
                BRepVertex { id: v3, point: Point3([2.0, 0.0, 0.0]), tolerance: 1.0e-7 },
            ],
            edges: vec![
                BRepEdge {
                    id: e1, vertices: vec![v1, v2],
                    curve: CurveGeometry::Line {
                        origin: Point3([0.0, 0.0, 0.0]), direction: Direction3([1.0, 0.0, 0.0]),
                    },
                    range: ParameterRange { start: 0.0, end: 1.0 },
                    orientation: Orientation::Forward, tolerance: 1.0e-7, is_closed: false,
                },
                BRepEdge {
                    id: e2, vertices: vec![v2, v3],
                    curve: CurveGeometry::Line {
                        origin: Point3([1.0, 0.0, 0.0]), direction: Direction3(second_direction),
                    },
                    range: ParameterRange { start: 0.0, end: 1.0 },
                    orientation: Orientation::Forward, tolerance: 1.0e-7, is_closed: false,
                },
            ],
            wires: vec![cad_ir::topology::BRepWire {
                id: wire_id, edges: vec![e1, e2], edge_uses: Vec::new(), is_closed: false,
            }],
            loops: Vec::new(),
            coedges: Vec::new(),
            faces: vec![BRepFace {
                id: face_id, wires: vec![wire_id], wire_roles: vec![WireRole::Outer],
                edge_curves: Vec::new(), uv_bounds: None, u_periodic: false, v_periodic: false,
                surface: SurfaceGeometry::Plane {
                    origin: Point3([0.0, 0.0, 0.0]), normal: Direction3([0.0, 0.0, 1.0]),
                },
                orientation: Orientation::Forward, tolerance: 1.0e-7, material_index: None,
            }],
            shells: Vec::new(), solids: Vec::new(), regions: Vec::new(),
            bodies: Vec::new(), compounds: Vec::new(),
        }
    }

    fn square_projection_brep() -> BRepTopology {
        use cad_ir::topology::{BRepEdge, BRepFace, BRepVertex, Direction3, ParameterRange, WireRole};
        let vertices = [
            (TopologyId(101), Point3([0.0, 0.0, 0.0])),
            (TopologyId(102), Point3([1.0, 0.0, 0.0])),
            (TopologyId(103), Point3([1.0, 1.0, 0.0])),
            (TopologyId(104), Point3([0.0, 1.0, 0.0])),
        ];
        let edges = [
            (TopologyId(201), TopologyId(101), TopologyId(102), [1.0, 0.0, 0.0]),
            (TopologyId(202), TopologyId(102), TopologyId(103), [0.0, 1.0, 0.0]),
            (TopologyId(203), TopologyId(103), TopologyId(104), [-1.0, 0.0, 0.0]),
            (TopologyId(204), TopologyId(104), TopologyId(101), [0.0, -1.0, 0.0]),
        ];
        BRepTopology {
            vertices: vertices.iter().map(|(id, point)| BRepVertex {
                id: *id, point: point.clone(), tolerance: 1.0e-7,
            }).collect(),
            edges: edges.iter().map(|(id, start, end, direction)| {
                let origin = vertices.iter().find(|(vertex_id, _)| vertex_id == start).unwrap().1.clone();
                BRepEdge {
                    id: *id,
                    vertices: vec![*start, *end],
                    curve: CurveGeometry::Line { origin, direction: Direction3(*direction) },
                    range: ParameterRange { start: 0.0, end: 1.0 },
                    orientation: Orientation::Forward,
                    tolerance: 1.0e-7,
                    is_closed: false,
                }
            }).collect(),
            wires: vec![cad_ir::topology::BRepWire {
                id: TopologyId(301),
                edges: edges.iter().map(|(id, _, _, _)| *id).collect(),
                edge_uses: Vec::new(),
                is_closed: true,
            }],
            loops: Vec::new(),
            coedges: Vec::new(),
            faces: vec![BRepFace {
                id: TopologyId(401),
                wires: vec![TopologyId(301)],
                wire_roles: vec![WireRole::Outer],
                edge_curves: Vec::new(),
                uv_bounds: None,
                u_periodic: false,
                v_periodic: false,
                surface: SurfaceGeometry::Plane {
                    origin: Point3([0.0, 0.0, 0.0]),
                    normal: Direction3([0.0, 0.0, 1.0]),
                },
                orientation: Orientation::Forward,
                tolerance: 1.0e-7,
                material_index: None,
            }],
            shells: Vec::new(), solids: Vec::new(), regions: Vec::new(),
            bodies: Vec::new(), compounds: Vec::new(),
        }
    }

    #[test]
    fn quiddity_member_links_are_resolved_all_or_nothing() {
        let mapping = HashMap::from([(0usize, 9usize), (2usize, 12usize)]);
        assert_eq!(
            resolve_evidence_members(&[2, 0], 3, &mapping, 10).unwrap(),
            vec![12, 9],
        );
        assert!(resolve_evidence_members(&[3], 3, &mapping, 10).is_err());
        assert!(resolve_evidence_members(&[1], 3, &mapping, 10).is_err());
        let self_mapping = HashMap::from([(0usize, 10usize)]);
        assert!(resolve_evidence_members(&[0], 1, &self_mapping, 10).is_err());
        assert!(resolve_evidence_members(&[0, 0], 3, &mapping, 10).is_err());
    }

    #[test]
    fn draftwright_native_recognition_families_have_explicit_roles() {
        for family in [
            "cylindrical_profiles", "face_grooves", "annular_grooves",
            "round_grooves", "tapers", "v_grooves",
            "semicircular_blind_slots", "v_channels", "rectangular_through_notches",
            "section_passages", "prismatic_through_cuts",
            "cylindrical_pockets", "cylindrical_passages",
            "cylindrical_channels", "cylindrical_seats",
        ] {
            assert_eq!(
                quiddity_record_role(family, &serde_json::json!({})),
                QuiddityRecordRole::Feature,
                "Draftwright-supported family {family} must not be silently dropped",
            );
        }
        for family in [
            "modelled_thread_refusals", "pad_refusals", "pocket_refusals",
            "prismatic_pocket_refusals", "section_passage_refusals",
            "slot_refusals", "oriented_slot_refusals", "reconciliation_refusals",
            "polygonal_boss_refusals", "integration_budget_refusals",
            "section_recess_source_refusals",
        ] {
            assert_eq!(
                quiddity_record_role(family, &serde_json::json!({"reason": "test"})),
                QuiddityRecordRole::Refusal,
                "refusal family {family} must never be promoted to a machining feature",
            );
        }
        assert_eq!(
            quiddity_record_role("future_unknown_family", &serde_json::json!({})),
            QuiddityRecordRole::Unknown,
        );
    }

    #[test]
    fn quiddity_topology_index_mapping_rejects_duplicates_and_out_of_range_indices() {
        assert!(validate_topology_indices(&[0, 1], 2, "Face").is_ok());
        assert!(validate_topology_indices(&[1, 1], 2, "Face").is_err());
        assert!(validate_topology_indices(&[2], 2, "Edge").is_err());
        assert_eq!(
            map_face_indices(&[0, 1], &[TopologyId(20), TopologyId(10)]).unwrap(),
            vec![TopologyId(10), TopologyId(20)],
        );
        assert!(map_face_indices(&[0, 0], &[TopologyId(20)]).is_err());
        assert!(map_edge_indices(&[1], &[TopologyId(30)]).is_err());
    }

    #[test]
    fn machining_adapter_rejects_duplicate_topology_ids_before_conversion() {
        let mut brep = square_projection_brep();
        brep.edges[1].id = brep.edges[0].id;
        let error = build_haecceity_part(&brep, 1.0).err().unwrap();
        assert!(error.contains("拓扑校验失败"));
    }

    #[test]
    fn machining_adapter_rejects_invalid_unit_scales() {
        let brep = square_projection_brep();
        assert!(build_haecceity_part(&brep, 0.0).is_err());
        assert!(build_haecceity_part(&brep, f64::INFINITY).is_err());
    }

    #[test]
    fn hole_callout_uses_the_complete_quiddity_hole_record_schema() {
        let mut hole = empty_recognized_feature("holes", serde_json::json!({
            "axis": [0.0, 0.0, 1.0],
            "location": [0.0, 0.0, 0.0],
            "diameter": 8.0,
            "depth": 20.0,
            "bottom": "through",
            "cbore": {"diameter": 12.0, "depth": 2.0},
            "spotface": {"diameter": 14.0, "depth": 1.0},
            "csink": {"major_diameter": 16.0, "included_angle": 90.0, "depth": 1.5},
            "outer_steps": [{"diameter": 18.0, "depth": 3.0}],
            "far_steps": [{"diameter": 10.0, "depth": 2.0}],
            "mouth_chamfers": [{"diameter": 8.0, "angle": 45.0}],
            "exit_obstructions": [{"covered_fraction": 0.25}]
        }));
        hole.defining_faces.push(TopologyId(601));
        let candidates = build_drawing_annotation_candidates(&[hole], &[ProjectionView::Top]);
        let callout = candidates.iter()
            .find(|candidate| candidate.kind == DrawingAnnotationKind::HoleCallout)
            .unwrap();
        for expected in [
            "⌀8", "通", "沉孔 ⌀12", "锪平 ⌀14", "锥沉孔 ⌀16×90°",
            "外侧阶梯孔 ⌀18", "远端阶梯孔 ⌀10", "孔口倒角 ⌀8×45°", "出口遮挡 25%",
        ] {
            assert!(callout.text.contains(expected), "missing {expected} in {}", callout.text);
        }
    }

    #[test]
    fn overall_dimensions_are_measured_from_hlr_extrema_and_link_both_sources() {
        let corners = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]];
        let curves: Vec<_> = (0..4).map(|i| {
            let source = ProjectionSource::Edge(TopologyId(201 + i as u64));
            BRepProjectedCurve {
                id: ProjectionCurveId { view: ProjectionView::Top, source, segment_index: 0 },
                source, segment_index: 0, visible: true, class: ProjectionCurveClass::Sharp,
                points: vec![corners[i], corners[(i + 1) % 4]],
                exact: None,
            }
        }).collect();
        let views = vec![
            (ProjectionView::Top, curves.as_slice()),
            (ProjectionView::Isometric, curves.as_slice()),
        ];
        let dimensions = build_overall_dimension_candidates(&views);
        assert_eq!(dimensions.len(), 2);
        assert!(dimensions.iter().all(|item| item.kind == DrawingAnnotationKind::OverallDimension));
        assert!(dimensions.iter().all(|item| item.view == ProjectionView::Top));
        assert!(dimensions.iter().all(|item| (item.text.parse::<f64>().unwrap() - 2.0).abs() < 1.0e-6));
        assert!(dimensions.iter().all(|item| item.geometry.len() == 6));
        assert!(dimensions.iter().all(|item| !item.related_sources.is_empty()));
        assert!(dimensions.iter().all(|item| {
            curves.iter().any(|curve| curve.source == item.source)
                && item.related_sources.iter().all(|source| curves.iter().any(|curve| curve.source == *source))
        }));
    }

    #[test]
    fn drawing_camera_matches_occt_axis_convention() {
        for view in ProjectionView::ALL {
            let (direction, up) = view.camera();
            let frame = DrawingCamera::new(direction, up).unwrap();
            assert!((vector_dot(frame.x, frame.y)).abs() < 1.0e-12);
            assert!((vector_dot(frame.x, direction)).abs() < 1.0e-12);
            assert!((vector_dot(frame.y, direction)).abs() < 1.0e-12);
            assert!(vector_dot(frame.y, up) > 0.0);
        }
        let top = DrawingCamera::new([0.0,0.0,1.0], [0.0,1.0,0.0]).unwrap();
        assert_eq!(top.map([2.0,3.0,4.0]), [2.0,3.0]);
        let (direction,up)=ProjectionView::Front.camera();
        let front=DrawingCamera::new(direction,up).unwrap();
        assert_eq!(front.map([2.,3.,4.]),[2.,4.]);
        let (direction,up)=ProjectionView::Right.camera();
        let right=DrawingCamera::new(direction,up).unwrap();
        assert_eq!(right.map([2.,3.,4.]),[3.,4.]);
    }

    #[test]
    fn transition_boundary_chain_tracks_open_tangent_edges() {
        let brep = two_edge_transition_brep([1.0, 0.0, 0.0]);
        let chains = transition_boundary_chains(&brep, &BTreeSet::from([TopologyId(10)]));
        assert_eq!(chains.len(), 1);
        assert_eq!(chains[0].edge_ids, vec![TopologyId(4), TopologyId(5)]);
        assert!(!chains[0].closed);
        assert_eq!(chains[0].continuity, BoundaryContinuity::Tangent);
    }

    #[test]
    fn transition_boundary_chain_keeps_a_single_closed_edge_as_a_closed_chain() {
        let mut brep = two_edge_transition_brep([1.0, 0.0, 0.0]);
        brep.edges[0].vertices = vec![TopologyId(1)];
        brep.edges[0].is_closed = true;
        brep.edges[1].vertices = vec![TopologyId(2), TopologyId(3)];
        let chains = transition_boundary_chains(&brep, &BTreeSet::from([TopologyId(10)]));
        assert!(chains.iter().any(|chain| {
            chain.edge_ids == vec![TopologyId(4)] && chain.closed
        }));
    }

    #[test]
    fn transition_boundary_chain_reports_corner_without_calling_it_smooth() {
        let mut brep = two_edge_transition_brep([0.0, 1.0, 0.0]);
        brep.vertices[2].point = Point3([1.0, 1.0, 0.0]);
        let chains = transition_boundary_chains(&brep, &BTreeSet::from([TopologyId(10)]));
        assert_eq!(chains.len(), 1);
        assert_eq!(chains[0].continuity, BoundaryContinuity::Corner);
    }

    #[test]
    fn native_face_pair_summary_does_not_merge_conflicting_edge_classes() {
        let mut brep = two_edge_transition_brep([1.0, 0.0, 0.0]);
        let mut second = brep.faces[0].clone();
        second.id = TopologyId(11);
        brep.faces.push(second);
        let mut summary = summarize_raw_cad_ir_topology(&brep);
        assert_eq!(summary.adjacency_pairs, 1);
        let mut edges = BTreeMap::from([
            (TopologyId(4), EdgeAdjacencyKind::Convex),
            (TopologyId(5), EdgeAdjacencyKind::Concave),
        ]);
        apply_native_adjacencies(&brep, &mut summary, &edges);
        assert_eq!(summary.unknown_adjacencies, 1);
        assert_eq!(summary.convex_adjacencies, 0);
        edges.insert(TopologyId(5), EdgeAdjacencyKind::Convex);
        apply_native_adjacencies(&brep, &mut summary, &edges);
        assert_eq!(summary.convex_adjacencies, 1);
        assert_eq!(summary.unknown_adjacencies, 0);
    }

    #[test]
    fn raw_topology_report_survives_unconvertible_brep() {
        let empty = BRepTopology {
            vertices: Vec::new(), edges: Vec::new(), wires: Vec::new(), loops: Vec::new(),
            coedges: Vec::new(), faces: Vec::new(), shells: Vec::new(), solids: Vec::new(),
            regions: Vec::new(), bodies: Vec::new(), compounds: Vec::new(),
        };
        let report = recognize_brep(&empty, 1.0).unwrap();
        assert_eq!(report.topology.face_count, 0);
        assert!(report.features.is_empty());
        assert!(report.topo_features.is_empty());
        assert_eq!(report.recognizer_failure_count, 1);
        assert!(!report.diagnostics.is_empty());
    }

    #[test]
    fn upstream_cube_topology_preserves_source_face_and_edge_ids() {
        use crate::topology::topology_features::TopoGeomFeatureKind as K;
        let solid = cadrum::Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::new(2.,3.,4.));
        let snapshot = crate::step_snapshot::extract(&solid).expect("native snapshot");
        let brep = &snapshot.brep;
        let graph = BrepAag::build(brep).expect("source incidence");
        let built = build_haecceity_part(brep,1.0).expect("Haecceity input");
        let adjacency = classify_brep_adjacencies_from_part(&graph,&built.part);
        let mapped = map_part_topology(brep,&graph,&built.part,&adjacency).expect("source mapping");
        assert_eq!(mapped.iter().filter(|f|f.kind==K::PlaneFace).map(|f|f.entity_id).collect::<BTreeSet<_>>(),
            brep.faces.iter().map(|f|f.id).collect::<BTreeSet<_>>());
        assert_eq!(mapped.iter().filter(|f|f.kind==K::LineEdge).map(|f|f.entity_id).collect::<BTreeSet<_>>(),
            brep.edges.iter().map(|e|e.id).collect::<BTreeSet<_>>());
        let expected = graph.pairs().keys().filter(|&&(left,right)| {
            built.part.arc(graph.face_index(left).unwrap(),graph.face_index(right).unwrap()).is_some()
        }).copied().collect::<BTreeSet<_>>();
        let actual = mapped.iter().filter(|f| matches!(f.kind,
            K::ConvexFacePair | K::ConcaveFacePair | K::SmoothFacePair | K::UnknownDihedralFacePair))
            .map(|f| { assert_eq!(f.related_entity_ids.len(),1); (f.entity_id,f.related_entity_ids[0]) })
            .collect::<BTreeSet<_>>();
        assert_eq!(actual,expected);
        assert_eq!(actual.len(),12);
    }

    #[test]
    fn native_measure_relation_semantics_are_not_extended_by_adapter() {
        use crate::topology::topology_features::TopoGeomFeatureKind as K;
        use quiddity::kernel::measure::{Axis,Plane};
        let axis=|point,direction,radius| NativeRelationCarrier::Axis(Axis::new(point,direction,radius));
        let plane=|normal,point| NativeRelationCarrier::Plane(Plane::new(normal,point));
        let kinds=|a,b| native_relation_kinds(a,b).into_iter().flatten().collect::<BTreeSet<_>>();
        let x=axis([0.,0.,0.],[1.,0.,0.],2.);
        let coaxial_other_radius=axis([5.,0.,0.],[-1.,0.,0.],3.);
        let same=kinds(x,coaxial_other_radius);
        assert!(same.contains(&K::CoaxialFaces));
        assert!(same.contains(&K::ParallelAxes));
        assert!(!same.contains(&K::SameDiameterCoaxialFaces));
        assert!(kinds(x,axis([1.,0.,0.],[1.,0.,0.],2.)).contains(&K::SameDiameterCoaxialFaces));
        assert!(!kinds(x,axis([0.,1.,0.],[1.,0.,0.],2.)).contains(&K::CoaxialFaces));
        // These skew axes have square directions, not an intersection.
        let skew=axis([0.,0.,10.],[0.,1.,0.],2.);
        assert_eq!(kinds(x,skew),BTreeSet::from([K::PerpendicularAxes]));
        let p=plane([0.,0.,1.],[0.,0.,0.]);
        let opposite=plane([0.,0.,-1.],[0.,0.,0.]);
        assert_eq!(kinds(p,opposite),BTreeSet::from([K::ParallelFaces]));
        assert!(kinds(p,plane([0.,0.,1.],[3.,4.,0.])).contains(&K::CoplanarFaces));
        assert_eq!(kinds(p,x),BTreeSet::from([K::AxisParallelToPlane]));
        assert_eq!(kinds(p,axis([0.,0.,0.],[0.,0.,1.],2.)),BTreeSet::from([K::AxisNormalToPlane]));
    }

    #[test]
    fn native_measure_cube_pairs_and_budget_are_exact() {
        use crate::topology::topology_features::TopoGeomFeatureKind as K;
        let solid=cadrum::Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::new(2.,3.,4.));
        let source=crate::step_snapshot::extract(&solid).expect("native snapshot");
        let built=build_haecceity_part(&source.brep,1.0).expect("Haecceity input");
        let mut summary=GeometryTopologySummary::default();
        let mapped=map_native_geometry_relations(&source.brep,&built.part,&mut summary,15).unwrap();
        assert_eq!(summary.native_relation_eligible_faces,6);
        assert_eq!(summary.native_relation_candidate_pairs,15);
        assert_eq!(summary.native_relation_checked_pairs,15);
        assert_eq!(mapped.iter().filter(|r|r.kind==K::ParallelFaces).count(),3);
        assert_eq!(mapped.iter().filter(|r|r.kind==K::PerpendicularFaces).count(),12);
        assert_eq!(mapped.iter().filter(|r|r.kind==K::CoplanarFaces).count(),0);
        let face_ids=source.brep.faces.iter().map(|f|f.id).collect::<BTreeSet<_>>();
        assert!(mapped.iter().all(|r|face_ids.contains(&r.entity_id)
            && r.related_entity_ids.len()==1 && face_ids.contains(&r.related_entity_ids[0])
            && r.entity_id!=r.related_entity_ids[0]));
        let skipped=map_native_geometry_relations(&source.brep,&built.part,&mut summary,14).unwrap();
        assert!(skipped.is_empty());
        assert_eq!(summary.native_relation_candidate_pairs,15);
        assert_eq!(summary.native_relation_checked_pairs,0);
        assert_eq!(summary.native_relation_skipped_groups,1);
    }

    #[test]
    fn unknown_units_are_never_guessed() {
        assert!(recognize_brep(&BRepTopology {
            vertices: Vec::new(), edges: Vec::new(), wires: Vec::new(), loops: Vec::new(),
            coedges: Vec::new(), faces: Vec::new(), shells: Vec::new(), solids: Vec::new(),
            regions: Vec::new(), bodies: Vec::new(), compounds: Vec::new(),
        }, f64::NAN).is_err());
    }
}
