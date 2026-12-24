//! AAG-rs AI recognition engine: Drafton's third recognition engine, alongside
//! Haecceity (geometry analysis) and Quiddity (rule recognition).
//!
//! Contract:
//!  * The model input is the upstream gAAG feature representation extracted from
//!    the exact OCCT solid (unit-box scaled, 10 face attributes, 12 edge
//!    attributes, 7x5x5 UV grid, directed face adjacency). It is never derived
//!    from a CAD-IR approximation.
//!  * `GraphInput.face_ids` are Drafton's original Face IDs (`TopologyId.0`) in
//!    the same row order as the CAD-IR `BRepTopology.faces`; every predicted
//!    feature face is mapped back to its `TopologyId` and native OCCT face ID.
//!  * This module never mutates the recovered B-Rep, CAD-IR data, or the
//!    existing Quiddity / Haecceity results.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::time::Instant;

use aag_rs::{GraphInput, Model, Statistics};
use cad_ir::topology::{BRepTopology, SurfaceGeometry, TopologyId};
use cad_ir::{Document, GeometryId};
use cadrum::Solid;

use crate::machining::legacy_quiddity::FeatureCategory;

pub use aag_rs::features::CLASS_NAMES;

/// Number of face attribute channels in the gAAG protocol.
pub const FACE_ATTR_COUNT: usize = 10;
/// Number of edge attribute channels in the gAAG protocol.
pub const EDGE_ATTR_COUNT: usize = 12;
/// Flattened 7x5x5 UV grid size.
pub const GRID_SIZE: usize = 175;
/// Doubles per face row in the bridge protocol.
const FACE_ROW: usize = FACE_ATTR_COUNT + GRID_SIZE;
/// Doubles per directed edge row in the bridge protocol.
const EDGE_ROW: usize = 2 + EDGE_ATTR_COUNT;

/// One AAGNet predicted machining feature mapped back to Drafton identities.
#[derive(Clone, Debug)]
pub struct AagFeature {
    pub class_id: usize,
    pub class_name: &'static str,
    pub category: FeatureCategory,
    /// Original Drafton Face IDs (`TopologyId`) predicted as members of this feature.
    pub faces: Vec<TopologyId>,
    /// Original Drafton Face IDs predicted as bottom faces of this feature.
    pub bottom_faces: Vec<TopologyId>,
    /// Native OCCT TShape face IDs for `faces` (present only for verified mappings).
    pub native_face_ids: Vec<u64>,
    /// Native OCCT TShape face IDs for `bottom_faces`.
    pub bottom_native_face_ids: Vec<u64>,
}

impl AagFeature {
    pub fn label_zh(&self) -> &'static str {
        class_label_zh(self.class_id)
    }
}

/// Per-geometry AAG recognition record, including the exact graph input.
pub struct AagGeometryResult {
    pub geometry_id: GeometryId,
    pub face_count: usize,
    pub directed_edge_count: usize,
    pub checkpoint: String,
    pub elapsed_seconds: f64,
    pub features: Vec<AagFeature>,
    /// Per-class predicted feature counts (25 MFInstSeg classes; stock excluded from features).
    pub class_counts: [usize; 25],
    /// Row order identity table: `(TopologyId, native OCCT face id)` per graph node.
    pub face_identity: Vec<(TopologyId, Option<u64>)>,
    /// Exact upstream gAAG input fed to AAGNet (row order == `face_identity`).
    pub graph: GraphInput,
}

impl AagGeometryResult {
    /// Export the full AI record (features + original Face/Topology IDs + graph input).
    pub fn export_json(&self) -> serde_json::Value {
        let features = self.features.iter().map(|feature| {
            serde_json::json!({
                "class_id": feature.class_id,
                "class_name": feature.class_name,
                "category": feature.category.label(),
                "face_ids": feature.faces.iter().map(|id| id.0).collect::<Vec<_>>(),
                "bottom_face_ids": feature.bottom_faces.iter().map(|id| id.0).collect::<Vec<_>>(),
                "native_face_ids": feature.native_face_ids,
                "bottom_native_face_ids": feature.bottom_native_face_ids,
            })
        }).collect::<Vec<_>>();
        let identity = self.face_identity.iter().enumerate().map(|(row, (topology_id, native))| {
            serde_json::json!({
                "row": row,
                "topology_id": topology_id.0,
                "occt_face_id": native,
                "face_attr": self.graph.face_attr[row],
            })
        }).collect::<Vec<_>>();
        serde_json::json!({
            "schema": "drafton.aag-rs.recognition.v1",
            "engine": "AAG-rs (AAGNet MFInstSeg)",
            "geometry_id": self.geometry_id.0,
            "checkpoint": self.checkpoint,
            "elapsed_seconds": self.elapsed_seconds,
            "face_count": self.face_count,
            "directed_edge_count": self.directed_edge_count,
            "class_counts": CLASS_NAMES.iter().enumerate()
                .map(|(id, name)| serde_json::json!({"class_id": id, "class_name": name, "count": self.class_counts[id]}))
                .collect::<Vec<_>>(),
            "features": features,
            "face_identity": identity,
            "graph": &self.graph,
        })
    }
}

/// Chinese display label for an MFInstSeg class ID.
pub fn class_label_zh(class_id: usize) -> &'static str {
    match class_id {
        0 => "倒角",
        1 => "通孔",
        2 => "三角通孔",
        3 => "矩形通孔",
        4 => "六边形通孔",
        5 => "三角通槽",
        6 => "矩形通槽",
        7 => "圆形通槽",
        8 => "矩形通台阶",
        9 => "双侧通台阶",
        10 => "斜通台阶",
        11 => "O 形圈槽",
        12 => "盲孔",
        13 => "三角型腔",
        14 => "矩形型腔",
        15 => "六边型腔",
        16 => "圆端型腔",
        17 => "矩形盲槽",
        18 => "V 圆端盲槽",
        19 => "H 圆端盲槽",
        20 => "三角盲台阶",
        21 => "圆盲台阶",
        22 => "矩形盲台阶",
        23 => "圆角",
        24 => "毛坯",
        _ => "未知类别",
    }
}

/// Map an MFInstSeg class to the shared machining category used by Drafton UI filters.
pub fn class_category(class_id: usize) -> FeatureCategory {
    match class_id {
        1 | 11 | 12 => FeatureCategory::Holes,
        2 | 3 | 4 | 5 | 6 | 7 | 17 | 18 | 19 => FeatureCategory::Slots,
        8 | 9 | 10 | 20 | 21 | 22 => FeatureCategory::Bosses,
        13 | 14 | 15 | 16 => FeatureCategory::Pockets,
        0 | 23 => FeatureCategory::EdgeTreatments,
        _ => FeatureCategory::Other,
    }
}

/// Resolve the pinned upstream AAGNet checkpoint path.
///
/// Order: `AAGNET_CHECKPOINT` env var, executable-adjacent `models/` folders,
/// workspace `assets/models/`, then the local development cache path.
pub fn resolve_checkpoint() -> Result<PathBuf, String> {
    if let Ok(value) = std::env::var("AAGNET_CHECKPOINT") {
        let trimmed = value.trim();
        if !trimmed.is_empty() {
            let path = PathBuf::from(trimmed);
            if path.is_file() {
                return Ok(path);
            }
            return Err(format!("AAGNET_CHECKPOINT 指向的权重文件不存在：{}", path.display()));
        }
    }
    let mut candidates = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            candidates.push(dir.join("weight_on_MFInstseg.pth"));
            candidates.push(dir.join("models").join("weight_on_MFInstseg.pth"));
            candidates.push(dir.join("assets").join("models").join("weight_on_MFInstseg.pth"));
        }
    }
    candidates.push(PathBuf::from("assets/models/weight_on_MFInstseg.pth"));
    candidates.push(PathBuf::from("D:/navifuse/models/weight_on_MFInstseg.pth"));
    for candidate in &candidates {
        if candidate.is_file() {
            return Ok(candidate.clone());
        }
    }
    let tried = candidates.iter().map(|path| path.display().to_string()).collect::<Vec<_>>().join("；");
    Err(format!(
        "未找到 AAGNet 权重 weight_on_MFInstseg.pth。请设置环境变量 AAGNET_CHECKPOINT（已尝试：{tried}）"
    ))
}

/// Loaded AAG-rs engine (weights + upstream attribute statistics).
pub struct AagEngine {
    model: Model,
    stats: Statistics,
    checkpoint: PathBuf,
}

impl AagEngine {
    /// Load and verify the pinned upstream checkpoint (Git blob hash checked by AAG-rs).
    pub fn load() -> Result<Self, String> {
        let checkpoint = resolve_checkpoint()?;
        let model = Model::load_pretrained(&checkpoint)
            .map_err(|error| format!("加载 AAGNet 权重失败（{}）：{error}", checkpoint.display()))?;
        let stats = Statistics::upstream()
            .map_err(|error| format!("加载 AAG-rs 属性统计失败：{error}"))?;
        Ok(Self { model, stats, checkpoint })
    }

    pub fn checkpoint(&self) -> &Path {
        &self.checkpoint
    }

    /// Run AAGNet on one exact solid and map every predicted face back to
    /// Drafton's original Face IDs.
    pub fn recognize(
        &self,
        geometry_id: GeometryId,
        brep: &BRepTopology,
        solid: &Solid,
        occt_face_ids: &HashMap<TopologyId, u64>,
        identity_reference: Option<&serde_json::Value>,
    ) -> Result<AagGeometryResult, String> {
        let started = Instant::now();
        let graph = extract_graph(brep, solid)?;
        verify_face_row_identity(brep, &graph, identity_reference)?;
        let face_identity = brep.faces.iter()
            .map(|face| (face.id, occt_face_ids.get(&face.id).copied()))
            .collect::<Vec<_>>();
        let predictions = self.model.predict_features(&graph, &self.stats)
            .map_err(|error| format!("AAGNet 推理失败：{error}"))?;
        let known: HashSet<TopologyId> = brep.faces.iter().map(|face| face.id).collect();
        let mut features = Vec::with_capacity(predictions.features.len());
        let mut class_counts = [0usize; 25];
        for predicted in predictions.features {
            let Some(class_name) = CLASS_NAMES.get(predicted.class_id).copied() else {
                return Err(format!("AAGNet 输出未知类别编号 {}", predicted.class_id));
            };
            class_counts[predicted.class_id] += 1;
            let map_faces = |ids: Vec<u64>| -> Result<(Vec<TopologyId>, Vec<u64>), String> {
                let mut topology_ids = Vec::with_capacity(ids.len());
                let mut native_ids = Vec::new();
                for raw in ids {
                    let id = TopologyId(raw);
                    if !known.contains(&id) {
                        return Err(format!(
                            "AAGNet 输出引用了不属于该 B-Rep 的 Face ID {raw}；拒绝映射"
                        ));
                    }
                    topology_ids.push(id);
                    if let Some(native) = occt_face_ids.get(&id) {
                        native_ids.push(*native);
                    }
                }
                Ok((topology_ids, native_ids))
            };
            let (faces, native_face_ids) = map_faces(predicted.face_ids)?;
            let (bottom_faces, bottom_native_face_ids) = map_faces(predicted.bottom_face_ids)?;
            features.push(AagFeature {
                class_id: predicted.class_id,
                class_name,
                category: class_category(predicted.class_id),
                faces,
                bottom_faces,
                native_face_ids,
                bottom_native_face_ids,
            });
        }
        Ok(AagGeometryResult {
            geometry_id,
            face_count: graph.face_ids.len(),
            directed_edge_count: graph.edge_src.len(),
            checkpoint: self.checkpoint.display().to_string(),
            elapsed_seconds: started.elapsed().as_secs_f64(),
            features,
            class_counts,
            face_identity,
            graph,
        })
    }
}

/// Extract the upstream gAAG graph for one OCCT solid and bind each face row to
/// the corresponding CAD-IR `TopologyId`.
pub fn extract_graph(brep: &BRepTopology, solid: &Solid) -> Result<GraphInput, String> {
    let mut payload = Vec::new();
    Solid::write_brep([solid], &mut payload)
        .map_err(|error| format!("gAAG 输入：序列化 OCCT 实体失败：{error:?}"))?;
    let data = occt_topology::extract_gaag_graph(&payload)
        .map_err(|error| format!("gAAG 特征提取失败：{error}"))?;
    parse_gaag_protocol(&data, brep)
}

fn protocol_usize(value: f64, what: &str) -> Result<usize, String> {
    if value.is_finite() && value >= 0.0 && value.fract() == 0.0 && value <= 16_777_216.0 {
        Ok(value as usize)
    } else {
        Err(format!("gAAG 协议字段 {what} 不是有效整数：{value}"))
    }
}

/// Decode the flat f64 bridge protocol into an `aag_rs::GraphInput`.
///
/// Row order follows `TopExp::MapShapes(FACE)` on the serialized solid, which is
/// identical to the CAD-IR `BRepTopology.faces` order produced by the same
/// snapshot extraction. A face count mismatch is rejected instead of guessing.
pub fn parse_gaag_protocol(data: &[f64], brep: &BRepTopology) -> Result<GraphInput, String> {
    if data.len() < 3 {
        return Err("gAAG 提取结果缺少协议头".into());
    }
    if data[0] != 1.0 {
        return Err(format!("不支持的 gAAG 协议版本：{}", data[0]));
    }
    let face_count = protocol_usize(data[1], "face_count")?;
    let edge_count = protocol_usize(data[2], "directed_edge_count")?;
    let expected = 3usize
        .checked_add(face_count.checked_mul(FACE_ROW).ok_or("gAAG 面数溢出")?)
        .and_then(|value| value.checked_add(edge_count.checked_mul(EDGE_ROW)?))
        .ok_or("gAAG 结果长度溢出")?;
    if data.len() != expected {
        return Err(format!("gAAG 提取结果长度不一致：{} vs 期望 {expected}", data.len()));
    }
    if face_count != brep.faces.len() {
        return Err(format!(
            "gAAG 面数与 CAD-IR 原始 B-Rep 不一致（提取 {face_count} vs 原始 {}）；拒绝在未对齐的情况下映射 Face 身份",
            brep.faces.len()
        ));
    }
    let mut face_ids = Vec::with_capacity(face_count);
    let mut face_attr = Vec::with_capacity(face_count);
    let mut face_grid = Vec::with_capacity(face_count);
    let mut seen = HashSet::with_capacity(face_count);
    let mut offset = 3usize;
    for face in &brep.faces {
        if !seen.insert(face.id) {
            return Err(format!("CAD-IR B-Rep 中存在重复 Face ID {}", face.id.0));
        }
        face_ids.push(face.id.0);
        let mut attributes = [0.0_f32; FACE_ATTR_COUNT];
        for (index, slot) in attributes.iter_mut().enumerate() {
            *slot = data[offset + index] as f32;
        }
        face_attr.push(attributes);
        let grid_start = offset + FACE_ATTR_COUNT;
        face_grid.push(
            data[grid_start..grid_start + GRID_SIZE]
                .iter()
                .map(|&value| value as f32)
                .collect::<Vec<f32>>(),
        );
        offset += FACE_ROW;
    }
    let mut edge_src = Vec::with_capacity(edge_count);
    let mut edge_dst = Vec::with_capacity(edge_count);
    let mut edge_attr = Vec::with_capacity(edge_count);
    for _ in 0..edge_count {
        let src = protocol_usize(data[offset], "edge_src")?;
        let dst = protocol_usize(data[offset + 1], "edge_dst")?;
        if src >= face_count || dst >= face_count {
            return Err(format!("gAAG 边端点越界：{src} -> {dst}（面数 {face_count}）"));
        }
        edge_src.push(src);
        edge_dst.push(dst);
        let mut attributes = [0.0_f32; EDGE_ATTR_COUNT];
        for (index, slot) in attributes.iter_mut().enumerate() {
            *slot = data[offset + 2 + index] as f32;
        }
        edge_attr.push(attributes);
        offset += EDGE_ROW;
    }
    let graph = GraphInput { face_ids, face_attr, edge_src, edge_dst, edge_attr, face_grid };
    graph.validate().map_err(|error| format!("gAAG 输入校验失败：{error}"))?;
    Ok(graph)
}


/// Verify that the gAAG graph rows follow the CAD-IR `BRepTopology.faces` order
/// before any predicted face ID is mapped back to Drafton identities.
///
/// 1. Analytic surface flags of each row must match the CAD-IR face carrier.
/// 2. When the STEP identity witness is available, per-row scaled face area and
///    centroid must be consistent (single uniform scale + translation) with the
///    original face area/centroid recorded for that exact face order.
fn verify_face_row_identity(
    brep: &BRepTopology,
    graph: &GraphInput,
    identity_reference: Option<&serde_json::Value>,
) -> Result<(), String> {
    if graph.face_ids.len() != brep.faces.len() {
        return Err(format!(
            "gAAG 面行数 {} 与 CAD-IR 原始 Face 数 {} 不一致；拒绝映射",
            graph.face_ids.len(), brep.faces.len()
        ));
    }
    for (row, face) in brep.faces.iter().enumerate() {
        let flags = &graph.face_attr[row][..5];
        // CAD-IR `Other` (non-analytic carriers, including OCCT degenerate
        // tori that gAAG still reports as Torus) does not pin an analytic
        // class; row alignment for those faces is proven by the STEP witness.
        let expected: Option<[f32; 5]> = match &face.surface {
            SurfaceGeometry::Plane { .. } => Some([1.0, 0.0, 0.0, 0.0, 0.0]),
            SurfaceGeometry::Cylinder { .. } => Some([0.0, 1.0, 0.0, 0.0, 0.0]),
            SurfaceGeometry::Cone { .. } => Some([0.0, 0.0, 1.0, 0.0, 0.0]),
            SurfaceGeometry::Sphere { .. } => Some([0.0, 0.0, 0.0, 1.0, 0.0]),
            SurfaceGeometry::Torus { .. } => Some([0.0, 0.0, 0.0, 0.0, 1.0]),
            _ => None,
        };
        if let Some(expected) = expected {
            if flags.iter().zip(expected.iter()).any(|(actual, want)| (*actual - *want).abs() > 0.5) {
                return Err(format!(
                    "gAAG 输入第 {row} 行曲面类型与 CAD-IR Face {} 不一致；面行顺序未对齐，拒绝映射 Face 身份",
                    face.id.0
                ));
            }
        }
    }
    let Some(reference) = identity_reference else { return Ok(()); };
    let Some(witness_faces) = reference.get("faces").and_then(|value| value.as_array()) else { return Ok(()); };
    if witness_faces.len() != brep.faces.len() {
        return Err(format!(
            "STEP 身份见证面数 {} 与 CAD-IR 原始 Face 数 {} 不一致",
            witness_faces.len(), brep.faces.len()
        ));
    }
    let mut area_ratios = Vec::with_capacity(witness_faces.len());
    let mut original_centers = Vec::with_capacity(witness_faces.len());
    let mut scaled_centers = Vec::with_capacity(witness_faces.len());
    for (row, entry) in witness_faces.iter().enumerate() {
        let original_area = entry.get("area_mm2").and_then(|value| value.as_f64())
            .ok_or_else(|| format!("STEP 身份见证第 {row} 个面缺少面积"))?;
        let center = entry.get("center_mm").and_then(|value| value.as_array())
            .ok_or_else(|| format!("STEP 身份见证第 {row} 个面缺少质心"))?;
        if center.len() != 3 || !(original_area > 0.0) {
            return Err(format!("STEP 身份见证第 {row} 个面签名无效"));
        }
        let mut original_center = [0.0_f64; 3];
        for axis in 0..3 {
            original_center[axis] = center[axis].as_f64()
                .ok_or_else(|| format!("STEP 身份见证第 {row} 个面质心非数值"))?;
        }
        let scaled_area = graph.face_attr[row][5] as f64;
        area_ratios.push(scaled_area / original_area);
        original_centers.push(original_center);
        scaled_centers.push([
            graph.face_attr[row][7] as f64,
            graph.face_attr[row][8] as f64,
            graph.face_attr[row][9] as f64,
        ]);
    }
    if !area_ratios.is_empty() {
        let ratio = area_ratios.iter().sum::<f64>() / area_ratios.len() as f64;
        if !(ratio > 0.0) || area_ratios.iter().any(|value| ((value - ratio) / ratio).abs() > 1.0e-3) {
            return Err("gAAG 输入面面积比例与 STEP 身份见证不一致；面行顺序未对齐，拒绝映射 Face 身份".into());
        }
        let scale = ratio.sqrt();
        let base_original = original_centers[0];
        let base_scaled = scaled_centers[0];
        let mut extent = 0.0_f64;
        for center in &original_centers {
            for axis in 0..3 { extent = extent.max((center[axis] - base_original[axis]).abs()); }
        }
        let tolerance = (1.0e-3 * scale * extent).max(1.0e-5);
        for row in 1..witness_faces.len() {
            for axis in 0..3 {
                let predicted = scale * (original_centers[row][axis] - base_original[axis]);
                let actual = scaled_centers[row][axis] - base_scaled[axis];
                if (predicted - actual).abs() > tolerance {
                    return Err(format!(
                        "gAAG 输入第 {row} 行面质心与 STEP 身份见证不一致（偏差 {:.3e}）；面行顺序未对齐，拒绝映射 Face 身份",
                        (predicted - actual).abs()
                    ));
                }
            }
        }
    }
    Ok(())
}

/// Build and verify the original CAD-IR -> native OCCT identity map for an
/// exact solid re-read through the STEP/XDE reader.
///
/// The native snapshot rows and a fresh XDE read of the same definition solid
/// both follow `MapShapes(FACE)` / `MapShapes(EDGE)` order. The mapping is only
/// accepted after every row is checked against the independent STEP identity
/// witness (face area/centroid) and the edge geometry/incidence relation.
pub fn xde_solid_identity_map(
    brep: &BRepTopology,
    solid: &Solid,
    identity_reference: Option<&serde_json::Value>,
) -> Result<(HashMap<TopologyId, u64>, HashMap<TopologyId, u64>), String> {
    let native_faces = solid.iter_face().collect::<Vec<_>>();
    let native_edges = solid.iter_edge().collect::<Vec<_>>();
    if native_faces.len() != brep.faces.len() || native_edges.len() != brep.edges.len() {
        return Err(format!(
            "XDE 重读实体拓扑数量不一致：面 {}/{}，边 {}/{}",
            native_faces.len(), brep.faces.len(), native_edges.len(), brep.edges.len()
        ));
    }
    let reference = identity_reference
        .ok_or("缺少 STEP 身份见证，无法验证 XDE 重读的面行顺序")?;
    let witness_rows = reference.get("faces").and_then(|value| value.as_array())
        .ok_or("STEP 身份见证缺少面签名")?;
    if witness_rows.len() != brep.faces.len() {
        return Err(format!(
            "STEP 身份见证面数 {} 与 CAD-IR 原始 Face 数 {} 不一致",
            witness_rows.len(), brep.faces.len()
        ));
    }
    let mut rows_by_id = HashMap::with_capacity(witness_rows.len());
    for row in witness_rows {
        let id = row.get("face_id").and_then(|value| value.as_u64())
            .ok_or("STEP 身份见证缺少 Face ID")?;
        let area = row.get("area_mm2").and_then(|value| value.as_f64())
            .ok_or_else(|| format!("STEP 身份见证 Face {id} 缺少面积"))?;
        let center = row.get("center_mm").and_then(|value| value.as_array())
            .ok_or_else(|| format!("STEP 身份见证 Face {id} 缺少质心"))?;
        if center.len() != 3 || !(area > 0.0) {
            return Err(format!("STEP 身份见证 Face {id} 签名无效"));
        }
        let mut point = [0.0_f64; 3];
        for axis in 0..3 {
            point[axis] = center[axis].as_f64()
                .ok_or_else(|| format!("STEP 身份见证 Face {id} 质心非数值"))?;
        }
        if rows_by_id.insert(id, (area, point)).is_some() {
            return Err(format!("STEP 身份见证存在重复 Face ID {id}"));
        }
    }
    let mut face_ids = HashMap::with_capacity(brep.faces.len());
    for (row, face) in brep.faces.iter().enumerate() {
        let (area, center) = *rows_by_id.get(&face.id.0)
            .ok_or_else(|| format!("STEP 身份见证缺少 CAD-IR Face {}", face.id.0))?;
        let native = &native_faces[row];
        let native_area = native.area();
        let native_center = native.center().to_array();
        let tolerance = (face.tolerance * 8.0).max(1.0e-5);
        let area_tolerance = area.abs() * 1.0e-6 + tolerance * tolerance;
        let center_tolerance = (1.0e-6 * area.sqrt()).max(tolerance);
        if (native_area - area).abs() > area_tolerance
            || (0..3).any(|axis| (native_center[axis] - center[axis]).abs() > center_tolerance)
        {
            return Err(format!(
                "XDE 重读第 {row} 个原生面与原始 Face {} 的签名不一致（面积 {:.6} vs {:.6}）；面行顺序未对齐，拒绝映射",
                face.id.0, native_area, area
            ));
        }
        face_ids.insert(face.id, native.id());
    }
    let vertices: HashMap<TopologyId, [f64; 3]> = brep.vertices.iter()
        .map(|vertex| (vertex.id, vertex.point.0)).collect();
    let vertex_tolerances: HashMap<TopologyId, f64> = brep.vertices.iter()
        .map(|vertex| (vertex.id, vertex.tolerance)).collect();
    let graph = crate::topology::brep_aag::BrepAag::build(brep)
        .map_err(|error| format!("CAD-IR B-Rep 邻接构建失败：{error}"))?;
    let mut native_incidence: HashMap<u64, HashSet<TopologyId>> = HashMap::new();
    for (row, face) in brep.faces.iter().enumerate() {
        for edge in native_faces[row].iter_edge() {
            native_incidence.entry(edge.id()).or_default().insert(face.id);
        }
    }
    let mut edge_ids = HashMap::with_capacity(brep.edges.len());
    for (row, edge) in brep.edges.iter().enumerate() {
        let native = &native_edges[row];
        let first_vertex = edge.vertices[0];
        let last_vertex = *edge.vertices.last()
            .ok_or_else(|| format!("CAD-IR Edge {} 缺少终点", edge.id.0))?;
        let start = *vertices.get(&first_vertex)
            .ok_or_else(|| format!("CAD-IR Edge {} 缺少起点", edge.id.0))?;
        let end = *vertices.get(&last_vertex)
            .ok_or_else(|| format!("CAD-IR Edge {} 终点不存在", edge.id.0))?;
        let native_start = native.start_point().to_array();
        let native_end = native.end_point().to_array();
        // Curve endpoints can deviate from the stored vertex point up to the
        // vertex tolerance (real STEP parts carry vertex tolerances of
        // 1e-5..4e-4 while edge tolerance stays 1e-7).
        let tolerance = (edge.tolerance * 8.0)
            .max(vertex_tolerances.get(&first_vertex).copied().unwrap_or(0.0) * 8.0)
            .max(vertex_tolerances.get(&last_vertex).copied().unwrap_or(0.0) * 8.0)
            .max(1.0e-5);
        let close = |a: [f64; 3], b: [f64; 3]| (0..3).all(|axis| (a[axis] - b[axis]).abs() <= tolerance);
        if native.is_closed() != edge.is_closed
            || !((close(start, native_start) && close(end, native_end))
                || (close(start, native_end) && close(end, native_start)))
        {
            return Err(format!(
                "XDE 重读第 {row} 条原生边与 CAD-IR Edge {} 不一致；边行顺序未对齐，拒绝映射",
                edge.id.0
            ));
        }
        let expected: HashSet<TopologyId> = graph.edge_faces(edge.id).iter().copied().collect();
        let actual: HashSet<TopologyId> = native_incidence.get(&native.id()).cloned().unwrap_or_default();
        if expected != actual {
            return Err(format!(
                "XDE 重读第 {row} 条原生边与 CAD-IR Edge {} 的邻接面不一致；边行顺序未对齐，拒绝映射",
                edge.id.0
            ));
        }
        edge_ids.insert(edge.id, native.id());
    }
    Ok((face_ids, edge_ids))
}

/// Re-read every STEP/XDE definition solid through the color-free XDE reader
/// and index them by `GeometryId` through the stored import witness.
/// Used only when the consumer could not restore an exact OCCT solid.
pub fn load_step_xde_solids(document: &Document) -> Result<HashMap<GeometryId, Solid>, String> {
    let path = document.source.source_path.as_deref()
        .ok_or("STEP 源文件路径缺失，无法重读 XDE 精确实体")?;
    let raw = occt_topology::read_step_xde(path)?;
    let mut solids = HashMap::new();
    let mut geometry_ids = document.geometries.keys().copied().collect::<Vec<_>>();
    geometry_ids.sort_by_key(|id| id.0);
    for geometry_id in geometry_ids {
        let Ok(reference) = crate::step_upstream::document_reference(document, geometry_id) else { continue; };
        let Some(definition) = reference.get("xde_definition_id").and_then(|value| value.as_u64()) else { continue; };
        let Some(solid_index) = reference.get("xde_solid_index").and_then(|value| value.as_u64()) else { continue; };
        let (Some(&start), Some(&count)) = (
            raw.definition_solid_start.get(definition as usize),
            raw.definition_solid_count.get(definition as usize),
        ) else { continue; };
        if solid_index >= count as u64 { continue; }
        let ordinal = start as usize + solid_index as usize;
        let (Some(&offset), Some(&length)) = (raw.solid_offset.get(ordinal), raw.solid_length.get(ordinal)) else { continue; };
        let end = offset.saturating_add(length);
        if end as usize > raw.brep_bytes.len() { continue; }
        let mut cursor = &raw.brep_bytes[offset as usize..end as usize];
        let mut parsed = Solid::read_brep(&mut cursor)
            .map_err(|error| format!("XDE 精确实体 {ordinal} 反序列化失败：{error:?}"))?;
        if parsed.len() != 1 {
            return Err(format!("XDE 精确实体 {ordinal} 包含 {} 个实体，期望 1 个", parsed.len()));
        }
        solids.insert(geometry_id, parsed.remove(0));
    }
    Ok(solids)
}

/// Exact solid recovered from the CAD-IR B-Rep itself, with its native OCCT
/// face/edge identity map.
pub struct RecoveredSolid {
    pub solid: Solid,
    pub occt_face_ids: HashMap<TopologyId, u64>,
    pub occt_edge_ids: HashMap<TopologyId, u64>,
}

/// Last-resort exact solid reconstruction from the CAD-IR B-Rep itself.
pub fn recover_kernel_neutral_solid(
    document: &Document,
    geometry_id: GeometryId,
    brep: &BRepTopology,
) -> Result<RecoveredSolid, String> {
    let frames = cad_ir::topology::BRepParameterFrames::from_document(document, geometry_id)?;
    let recovered = cad_ir_consumer::kernel_neutral_brep::recover_brep_with_frames(
        brep, &frames, cad_ir_consumer::kernel_neutral_brep::RecoveryOptions::default(),
    )?;
    if recovered.solids.len() != 1 {
        return Err(format!("CAD-IR 中性 B-Rep 恢复得到 {} 个实体（AAGNet 单实体要求 1 个）", recovered.solids.len()));
    }
    Ok(RecoveredSolid {
        solid: Solid::shallow(&recovered.solids[0]),
        occt_face_ids: recovered.face_ids,
        occt_edge_ids: recovered.edge_ids,
    })
}

/// Headless end-to-end validation: STEP -> CAD-IR -> exact OCCT solid ->
/// upstream gAAG graph -> AAGNet -> features mapped back to original Face IDs.
/// Writes a JSON report (and prints it when stdout is available).
pub fn run_cli(model: &Path, output: Option<&Path>) -> Result<(), String> {
    let document = crate::step_ir_import::import_step_with_progress(model, |_, _, _| {})?;
    let scene = cad_ir_consumer::consume(&document)
        .map_err(|errors| format!("CAD-IR consume failed: {errors:?}"))?;
    let engine = AagEngine::load()?;
    let mut geometries = Vec::new();
    let mut errors = Vec::new();
    let mut notes = Vec::new();
    let mut total_features = 0usize;
    let mut geometry_ids = document.geometries.keys().copied().collect::<Vec<_>>();
    geometry_ids.sort_by_key(|id| id.0);
    let mut xde_solids: Option<Result<HashMap<GeometryId, Solid>, String>> = None;
    for geometry_id in geometry_ids {
        let Some(geometry) = document.geometries.get(&geometry_id) else { continue; };
        let brep = match &geometry.data {
            cad_ir::GeometryData::BRep(brep) | cad_ir::GeometryData::Hybrid { brep, .. } => brep,
            _ => {
                notes.push(format!(
                    "Geometry {}：不是解析 B-Rep（可能仅有显示网格），AAG-rs 跳过（无法映射原始 Face ID）。",
                    geometry_id.0
                ));
                for diagnostic in &document.diagnostics {
                    if diagnostic.code == "step.definition_brep_unavailable"
                        || diagnostic.code == "step.definition_geometry_unavailable"
                    {
                        let related = match (diagnostic.source_id.as_ref(), geometry.source_id.as_ref()) {
                            (Some(a), Some(b)) => a.value == b.value
                                && (a.namespace == b.namespace
                                    || (a.namespace.starts_with("step.xde.")
                                        && b.namespace.starts_with("step.xde."))),
                            (None, _) => true,
                            _ => false,
                        };
                        if related {
                            notes.push(format!("  import diagnostic: {}", diagnostic.message));
                        }
                    }
                }
                continue;
            }
        };
        let outcome = (|| -> Result<AagGeometryResult, String> {
            let witness = crate::step_upstream::document_reference(&document, geometry_id).ok();
            let exact = scene.exact_geometries.iter().find(|item|
                item.geometry_id == geometry_id && !item.occt_solids.is_empty());
            let (solid, face_ids, edge_ids, source) = if let Some(exact) = exact {
                if exact.occt_solids.len() != 1 {
                    return Err(format!(
                        "Geometry {}：包含 {} 个 OCCT 实体（单实体 AAGNet 模型要求 1 个）",
                        geometry_id.0, exact.occt_solids.len()
                    ));
                }
                (
                    Solid::shallow(&exact.occt_solids[0]),
                    exact.occt_face_ids.clone(),
                    exact.occt_edge_ids.clone(),
                    "consume",
                )
            } else {
                let mut resolved = None;
                let xde = xde_solids.get_or_insert_with(|| load_step_xde_solids(&document));
                match xde {
                    Ok(map) => {
                        if let Some(solid) = map.get(&geometry_id) {
                            let solid = Solid::shallow(solid);
                            match xde_solid_identity_map(brep, &solid, witness.as_ref()) {
                                Ok((face_ids, edge_ids)) => {
                                    resolved = Some((solid, face_ids, edge_ids, "xde"));
                                }
                                Err(error) => {
                                    return Err(format!(
                                        "Geometry {}：consume 未恢复 OCCT 实体，XDE 重读实体身份映射被拒绝：{error}",
                                        geometry_id.0
                                    ));
                                }
                            }
                        }
                    }
                    Err(error) => {
                        notes.push(format!(
                            "Geometry {}：XDE 重读不可用（{error}），尝试 CAD-IR 中性 B-Rep 恢复。",
                            geometry_id.0
                        ));
                    }
                }
                match resolved {
                    Some(resolved) => resolved,
                    None => {
                        let recovered = recover_kernel_neutral_solid(&document, geometry_id, brep)
                            .map_err(|error| format!(
                                "Geometry {}：consume 未恢复 OCCT 实体，XDE 重读与 CAD-IR 中性 B-Rep 恢复均失败：{error}",
                                geometry_id.0
                            ))?;
                        (
                            recovered.solid,
                            recovered.occt_face_ids,
                            recovered.occt_edge_ids,
                            "kernel-neutral",
                        )
                    }
                }
            };
            let native = crate::NativeHlrInput {
                solids: vec![Solid::shallow(&solid)],
                shells: Vec::new(),
                occt_face_ids: face_ids.clone(),
                occt_edge_ids: edge_ids.clone(),
            };
            crate::verify_recovered_native_identity(brep, &native)
                .map_err(|error| format!("Geometry {}：OCCT 原始 Face/Edge 身份核验失败：{error}", geometry_id.0))?;
            let result = engine.recognize(geometry_id, brep, &solid, &face_ids, witness.as_ref())?;
            // Every AI output face must resolve to an original CAD-IR Face ID and its native OCCT face.
            for feature in &result.features {
                for id in feature.faces.iter().chain(feature.bottom_faces.iter()) {
                    if !brep.faces.iter().any(|face| face.id == *id) {
                        return Err(format!("AAGNet 特征引用了不存在的原始 Face ID {}", id.0));
                    }
                    if !face_ids.contains_key(id) {
                        return Err(format!("AAGNet 特征 Face ID {} 缺少 OCCT 原生面号映射", id.0));
                    }
                }
            }
            notes.push(format!(
                "Geometry {}：精确实体来源 = {source}；{} 面 / {} 条有向边；{} 项 AI 特征。",
                geometry_id.0, result.face_count, result.directed_edge_count, result.features.len()
            ));
            Ok(result)
        })();
        match outcome {
            Ok(result) => {
                total_features += result.features.len();
                geometries.push(result.export_json());
            }
            Err(error) => errors.push(error),
        }
    }
    let report = serde_json::json!({
        "schema": "drafton.aag-rs.cli.v1",
        "model": model.display().to_string(),
        "checkpoint": engine.checkpoint().display().to_string(),
        "geometry_count": geometries.len(),
        "feature_count": total_features,
        "errors": errors,
        "notes": notes,
        "geometries": geometries,
    });
    let text = serde_json::to_string_pretty(&report).map_err(|error| error.to_string())?;
    if let Some(path) = output {
        std::fs::write(path, &text).map_err(|error| format!("写入 {} 失败：{error}", path.display()))?;
    }
    println!("{text}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn class_categories_cover_all_mfinstseg_classes() {
        for class_id in 0..CLASS_NAMES.len() {
            let _ = class_label_zh(class_id);
            let category = class_category(class_id);
            assert_ne!(category, FeatureCategory::GeometryTopology);
        }
        assert_eq!(class_category(1), FeatureCategory::Holes);
        assert_eq!(class_category(14), FeatureCategory::Pockets);
        assert_eq!(class_category(0), FeatureCategory::EdgeTreatments);
    }

    #[test]
    fn protocol_rejects_face_count_mismatch() {
        let empty = BRepTopology {
            vertices: Vec::new(),
            edges: Vec::new(),
            wires: Vec::new(),
            loops: Vec::new(),
            coedges: Vec::new(),
            faces: Vec::new(),
            shells: Vec::new(),
            solids: Vec::new(),
            regions: Vec::new(),
            bodies: Vec::new(),
            compounds: Vec::new(),
        };
        let data = vec![1.0; 13];
        assert!(parse_gaag_protocol(&data, &empty).is_err());
        assert!(parse_gaag_protocol(&[], &empty).is_err());
        // A valid empty header (0 faces, 0 edges) is rejected by GraphInput validation.
        assert!(parse_gaag_protocol(&[1.0, 0.0, 0.0], &empty).is_err());
    }
}
