//! AI 评估预测业务层（第六至第九阶段）：模型注册表/按需推理接入、结果缓存、
//! 面级工艺着色、属性栏展示与 JSON 报告导出。
//!
//! 复用 `aag-rs::manufacturing` 的注册表与运行时：不在启动时加载权重，权重缺失或
//! 被隔离的模型只返回失败原因，不产生任何预测值；`process-gnn` 的输入来自
//! `occt-topology::extract_process_graph`（与训练数据生成器同口径的 10 维面属性、
//! 16 维边属性与面邻接），面行顺序与 CAD-IR `BRepTopology.faces` 一致，预测结果按
//! CAD-IR 原始 Face ID（`TopologyId`）映射回视口三角面。

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::sync::{mpsc, Arc};

use aag_rs::manufacturing::process_gnn::{
    aggregate_part_process, class_keys, ProcessGraphInput, EDGE_ATTR_DIM, FACE_ATTR_DIM,
    PROCESS_CLASSES,
};
use aag_rs::manufacturing::{
    builtin_runtime, AiPrediction, InferenceRequest, InferenceRuntime, PredictionEntity,
    PredictionStatus, PredictionTask, PredictionValue, VerificationStatus,
};

use crate::dfm::{execute_dfm_background, triangle_cad_face_ids};

/// 面级工艺颜色（9 类固定配色，按 CAD-IR Face ID 着色）。
fn process_srgb(class_index: usize) -> [f32; 3] {
    const PALETTE: [[f32; 3]; 9] = [
        [0.29, 0.56, 0.89], // 粗车 蓝
        [0.35, 0.72, 0.55], // 粗铣 绿
        [0.94, 0.66, 0.30], // 钻孔 橙
        [0.36, 0.79, 0.86], // 精车 青
        [0.56, 0.80, 0.38], // 精铣 黄绿
        [0.93, 0.50, 0.39], // 钻孔与铰孔 红橙
        [0.68, 0.55, 0.90], // 车削与磨削 紫
        [0.72, 0.78, 0.42], // 铣削与磨削 橄榄
        [0.90, 0.45, 0.70], // 钻孔与磨削 品红
    ];
    PALETTE[class_index.min(PALETTE.len() - 1)]
}

#[derive(Clone, Debug)]
pub struct AiFacePrediction {
    pub face_id: u64,
    pub class_index: usize,
    pub class_key: String,
    pub label_zh: String,
    pub probability: f32,
    pub probs: Vec<f32>,
}

#[derive(Clone, Debug)]
pub struct AiPartSummary {
    pub class_index: usize,
    pub class_key: String,
    pub label_zh: String,
    pub probability: f32,
    pub probs: Vec<f32>,
    pub derived: bool,
}

#[derive(Clone, Debug)]
pub struct AiGeometryResult {
    pub geometry_id: cad_ir::GeometryId,
    pub model_indices: Vec<usize>,
    pub face_count: usize,
    pub faces: Vec<AiFacePrediction>,
    pub part: Option<AiPartSummary>,
    pub signature: String,
    pub notes: Vec<String>,
}

/// 一条 AI 预测与 DFM 确定性结果的对照记录。
#[derive(Clone, Debug)]
pub struct AiComparisonRow {
    pub geometry_id: u64,
    pub status_key: &'static str,
    pub status_label: &'static str,
    pub ai_text: String,
    pub dfm_text: String,
    pub detail: String,
}

/// 并行模式后台任务消息（AI 与 DFM 在两个独立工作线程同时执行）。
pub enum AiBackgroundMessage {
    Completed {
        results: Vec<AiGeometryResult>,
        predictions: Vec<AiPrediction>,
        notes: Vec<String>,
        dfm_outcome: Option<crate::dfm::DfmRunOutcome>,
        dfm_notes: Vec<String>,
        elapsed_ms: u128,
    },
    Failed(String),
}

/// 后台评估任务句柄与取消令牌。
pub struct AiBackgroundTask {
    pub mode: AiMode,
    pub cancel: Arc<AtomicBool>,
    pub receiver: Option<mpsc::Receiver<AiBackgroundMessage>>,
    pub started: std::time::Instant,
}

impl AiBackgroundTask {
    pub fn cancel(&self) {
        self.cancel.store(true, std::sync::atomic::Ordering::SeqCst);
    }
}

impl std::fmt::Debug for AiBackgroundTask {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AiBackgroundTask")
            .field("mode", &self.mode)
            .field("cancelled", &self.cancel.load(std::sync::atomic::Ordering::SeqCst))
            .finish()
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum AiViewMode {
    Summary,
    Faces,
    Compare,
    History,
}

/// 分析模式（6.2）：纯 AI / AI+DFM 并行 / 按需交叉验证 / 复用已有结果。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AiMode {
    PureAi,
    Parallel,
    CrossValidate,
    Reuse,
}

impl AiMode {
    pub const ALL: [AiMode; 4] = [AiMode::PureAi, AiMode::Parallel, AiMode::CrossValidate, AiMode::Reuse];

    pub fn key(self) -> &'static str {
        match self {
            AiMode::PureAi => "pure_ai",
            AiMode::Parallel => "ai_dfm_parallel",
            AiMode::CrossValidate => "on_demand_cross_validation",
            AiMode::Reuse => "reuse_existing",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            AiMode::PureAi => "纯 AI 预测",
            AiMode::Parallel => "AI 与 DFM 并行分析",
            AiMode::CrossValidate => "按需交叉验证",
            AiMode::Reuse => "复用已有结果",
        }
    }

    pub fn description(self) -> &'static str {
        match self {
            AiMode::PureAi => "仅 AAG-rs 输出预测结果，不运行 DFM；不进行确定性验证。",
            AiMode::Parallel => "分别运行 DFM 与 AI，两类结果各自保留、由 Drafton 汇总对照，互不覆盖。",
            AiMode::CrossValidate => "AI 给出预测后，在 DFM 具备对应验证能力时调用确定性规则验证。",
            AiMode::Reuse => "直接复用已完成的 AI / DFM 结果，不重复运行；制造条件变化时 AI 重新评估。",
        }
    }
}

/// 分析范围（7.2）：全部已放置几何 / 结构树选中模型所在几何。
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum AiScope {
    All,
    Selected,
}

impl AiScope {
    pub const ALL: [AiScope; 2] = [AiScope::All, AiScope::Selected];

    pub fn label(self) -> &'static str {
        match self {
            AiScope::All => "全部已放置几何",
            AiScope::Selected => "选中模型所在几何",
        }
    }
}

/// 一次评估的快照，用于“同一零件不同制造条件 / 不同模型版本”的对比（9.2）。
#[derive(Clone, Debug)]
pub struct AiSnapshot {
    pub sequence: usize,
    pub mode: AiMode,
    pub conditions: String,
    pub weights_version: String,
    pub elapsed_ms: u128,
    pub geometry_count: usize,
    pub face_count: usize,
    /// (geometry_id, 推荐工艺, 概率)
    pub parts: Vec<(u64, String, f32)>,
}

pub struct AiState {
    pub runtime: Option<Arc<InferenceRuntime>>,
    pub model_root: Option<PathBuf>,
    pub results: Vec<AiGeometryResult>,
    /// 统一预测结果（TASK-42），与 DFM 结果分别保留、互不覆盖。
    pub predictions: Vec<AiPrediction>,
    /// 逐几何验证状态（TASK-43）。
    pub verification_statuses: Vec<(u64, VerificationStatus)>,
    /// 真实后台任务（并行模式）。
    pub background: Option<AiBackgroundTask>,
    pub show_window: bool,
    pub show_settings: bool,
    pub view_mode: AiViewMode,
    /// 面级工艺着色是否开启。
    pub color_overlay: bool,
    pub selected_face: Option<(cad_ir::GeometryId, u64)>,
    pub triangle_colors: HashMap<usize, HashMap<usize, [f32; 3]>>,
    pub status: String,
    pub notes: Vec<String>,
    pub last_elapsed_ms: u128,
    pub last_signature: String,
    /// 上次评估使用的条件签名（缓存/复用判断，含模型、几何与制造条件）。
    pub last_context: String,
    /// 上次评估的输入几何签名（复用前必须核对版本与输入）。
    pub last_input_signature: String,
    /// 上次评估的权重版本（复用前必须核对）。
    pub last_weights_version: String,
    pub report_status: String,
    // ---- 评估设置（7.2 / 6.3） ----
    pub mode: AiMode,
    pub scope: AiScope,
    pub process_condition: String,
    pub direction: String,
    pub material: String,
    pub equipment: String,
    pub parameters: String,
    pub enable_feasibility: bool,
    pub enable_performance: bool,
    pub enable_dfm_cross_check: bool,
    pub selected_model: String,
    // ---- 模型状态缓存（7.7） ----
    pub model_ready: Option<bool>,
    pub model_message: String,
    // ---- 三维拾取同步 / 历次评估快照 ----
    pub last_pick: (Option<usize>, Option<u64>),
    pub history: Vec<AiSnapshot>,
}

impl Default for AiState {
    fn default() -> Self {
        Self {
            runtime: None,
            model_root: None,
            results: Vec::new(),
            predictions: Vec::new(),
            verification_statuses: Vec::new(),
            background: None,
            show_window: false,
            show_settings: false,
            view_mode: AiViewMode::Summary,
            color_overlay: false,
            selected_face: None,
            triangle_colors: HashMap::new(),
            status: "尚未执行 AI 评估".into(),
            notes: Vec::new(),
            last_elapsed_ms: 0,
            last_signature: String::new(),
            last_context: String::new(),
            last_input_signature: String::new(),
            last_weights_version: String::new(),
            report_status: String::new(),
            mode: AiMode::PureAi,
            scope: AiScope::All,
            process_condition: String::new(),
            direction: String::new(),
            material: String::new(),
            equipment: String::new(),
            parameters: String::new(),
            enable_feasibility: false,
            enable_performance: false,
            enable_dfm_cross_check: true,
            selected_model: "process-gnn".into(),
            model_ready: None,
            model_message: "尚未检查模型状态".into(),
            last_pick: (None, None),
            history: Vec::new(),
        }
    }
}

impl AiState {
    /// 当前制造条件与分析配置的可读摘要（写入报告与快照）。
    pub fn conditions_summary(&self) -> String {
        let mut parts = Vec::new();
        let push = |parts: &mut Vec<String>, name: &str, value: &str| {
            if !value.trim().is_empty() {
                parts.push(format!("{name}={}", value.trim()));
            }
        };
        push(&mut parts, "制造工艺", &self.process_condition);
        push(&mut parts, "制造方向", &self.direction);
        push(&mut parts, "材料", &self.material);
        push(&mut parts, "设备", &self.equipment);
        push(&mut parts, "制造参数", &self.parameters);
        parts.push(format!("分析模式={}", self.mode.key()));
        parts.push(format!("分析范围={}", match self.scope {
            AiScope::All => "all",
            AiScope::Selected => "selected",
        }));
        parts.push(format!("可行性预测={}", self.enable_feasibility));
        parts.push(format!("性能预测={}", self.enable_performance));
        parts.push(format!("DFM交叉验证={}", self.enable_dfm_cross_check));
        parts.join("；")
    }

    /// 制造参数与分析配置签名：随 context 传入推理运行时，条件变化时缓存键随之失效。
    pub fn context_signature(&self) -> String {
        format!(
            "router|model={}|process={}|direction={}|material={}|equipment={}|parameters={}|cross_check={}",
            self.selected_model,
            self.process_condition.trim(),
            self.direction.trim(),
            self.material.trim(),
            self.equipment.trim(),
            self.parameters.trim(),
            self.enable_dfm_cross_check,
        )
    }

    /// 输入几何版本签名：几何 ID、实体数、面边数与精确几何来源共同决定，
    /// 供“复用已有结果”模式核对输入是否变化。
    pub fn input_signature(bundle: &crate::exact_geometry::ExactGeometryBundle) -> String {
        let mut entries: Vec<(u64, usize, usize, usize, String)> = bundle
            .entries
            .iter()
            .map(|(gid, entry)| {
                (
                    gid.0,
                    entry.solids.len(),
                    entry.occt_face_ids.len(),
                    entry.occt_edge_ids.len(),
                    format!("{:?}/{}", entry.source, entry.geometry_quality),
                )
            })
            .collect();
        entries.sort_by_key(|item| item.0);
        format!("{:?}", entries)
    }

    pub fn conditions_json(&self) -> serde_json::Value {
        serde_json::json!({
            "process": self.process_condition.trim(),
            "direction": self.direction.trim(),
            "material": self.material.trim(),
            "equipment": self.equipment.trim(),
            "parameters": self.parameters.trim(),
            "mode": self.mode.key(),
            "mode_label": self.mode.label(),
            "scope": match self.scope { AiScope::All => "all", AiScope::Selected => "selected" },
            "feasibility_enabled": self.enable_feasibility,
            "performance_enabled": self.enable_performance,
            "dfm_cross_validation_enabled": self.enable_dfm_cross_check,
            "selected_model": self.selected_model,
        })
    }
}

/// 模型权重与清单候选根目录（按优先级）：环境变量 → 可执行文件旁 → 当前目录 → 源码树。
pub fn model_root_candidates() -> Vec<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Ok(value) = std::env::var("DRAFTON_AI_MODEL_ROOT") {
        if !value.trim().is_empty() {
            candidates.push(PathBuf::from(value));
        }
    }
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            candidates.push(dir.join("assets"));
            candidates.push(dir.join("AAG-rs").join("assets"));
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        candidates.push(cwd.join("AAG-rs").join("assets"));
        candidates.push(cwd.join("assets"));
    }
    candidates.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("AAG-rs").join("assets"));
    candidates
}

/// 查找模型权重根目录：优先选择同时包含权重与制造模型清单的根目录，
/// 兼容仅有权重的可执行文件旁目录。
pub fn resolve_model_root() -> Option<PathBuf> {
    let candidates = model_root_candidates();
    candidates
        .iter()
        .find(|dir| {
            dir.join("process_gnn").join("weights.safetensors").exists()
                && aag_rs::manufacturing::manifest_path(dir).exists()
        })
        .or_else(|| {
            candidates
                .iter()
                .find(|dir| dir.join("process_gnn").join("weights.safetensors").exists())
        })
        .cloned()
}

fn graph_payload(
    document: &cad_ir::Document,
    geometry_id: cad_ir::GeometryId,
    solid: &cadrum::Solid,
) -> Result<ProcessGraphInput, String> {
    let geometry = document
        .geometries
        .get(&geometry_id)
        .ok_or_else(|| format!("几何 {} 不在文档中", geometry_id.0))?;
    let brep = match &geometry.data {
        cad_ir::GeometryData::BRep(brep) | cad_ir::GeometryData::Hybrid { brep, .. } => brep,
        _ => return Err("非 B-Rep 几何，无法提取工艺图".into()),
    };
    let mut payload = Vec::new();
    cadrum::Solid::write_brep([solid], &mut payload)
        .map_err(|error| format!("序列化 OCCT 实体失败：{error:?}"))?;
    let data = occt_topology::extract_process_graph(&payload)
        .map_err(|error| format!("工艺图特征提取失败：{error}"))?;
    if data.len() < 3 || data[0] != 1.0 {
        return Err("工艺图提取协议版本不支持".into());
    }
    let face_count = data[1] as usize;
    let edge_count = data[2] as usize;
    let expected = 3 + face_count * FACE_ATTR_DIM + edge_count * (2 + EDGE_ATTR_DIM);
    if data.len() != expected {
        return Err(format!("工艺图数据长度不符：{} vs {}", data.len(), expected));
    }
    if face_count != brep.faces.len() {
        return Err(format!(
            "工艺图面数 {} 与 CAD-IR 面数 {} 不一致，拒绝映射 Face 身份",
            face_count,
            brep.faces.len()
        ));
    }
    let face_ids: Vec<u64> = brep.faces.iter().map(|face| face.id.0).collect();
    let mut offset = 3;
    let mut face_attr = Vec::with_capacity(face_count);
    for _ in 0..face_count {
        let mut row = [0.0f32; FACE_ATTR_DIM];
        for (i, slot) in row.iter_mut().enumerate() {
            *slot = data[offset + i] as f32;
        }
        face_attr.push(row);
        offset += FACE_ATTR_DIM;
    }
    let mut edge_src = Vec::with_capacity(edge_count);
    let mut edge_dst = Vec::with_capacity(edge_count);
    let mut edge_attr = Vec::with_capacity(edge_count);
    for _ in 0..edge_count {
        let src = data[offset] as usize;
        let dst = data[offset + 1] as usize;
        let mut row = [0.0f32; EDGE_ATTR_DIM];
        for (i, slot) in row.iter_mut().enumerate() {
            *slot = data[offset + 2 + i] as f32;
        }
        edge_src.push(src);
        edge_dst.push(dst);
        edge_attr.push(row);
        offset += 2 + EDGE_ATTR_DIM;
    }
    let input = ProcessGraphInput { face_ids, face_attr, edge_src, edge_dst, edge_attr };
    input.validate().map_err(|error| format!("工艺图校验失败：{error}"))?;
    Ok(input)
}

fn signature_of(graph: &ProcessGraphInput) -> String {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    graph.face_ids.len().hash(&mut hasher);
    graph.edge_src.len().hash(&mut hasher);
    for row in &graph.face_attr {
        for v in row {
            v.to_bits().hash(&mut hasher);
        }
    }
    for row in &graph.edge_attr {
        for v in row {
            v.to_bits().hash(&mut hasher);
        }
    }
    format!("proc-{:016x}", hasher.finish())
}

fn summarize_part(predictions: &[AiPrediction], entity: PredictionEntity) -> Result<AiPartSummary, String> {
    let part = aggregate_part_process(predictions, entity).map_err(|e| e.to_string())?;
    let PredictionValue::Probabilities { probs, .. } = &part.value else {
        return Err("零件级汇总缺少概率".into());
    };
    let classes = class_keys();
    let (index, probability) = probs
        .iter()
        .enumerate()
        .fold((0usize, f32::NEG_INFINITY), |best, (i, &p)| {
            if p > best.1 { (i, p) } else { best }
        });
    Ok(AiPartSummary {
        class_index: index,
        class_key: classes[index].clone(),
        label_zh: PROCESS_CLASSES[index].zh.to_string(),
        probability,
        probs: probs.clone(),
        derived: part.derived,
    })
}

fn to_face_predictions(predictions: &[AiPrediction], face_ids: &[u64]) -> Result<Vec<AiFacePrediction>, String> {
    let classes = class_keys();
    let mut out = Vec::with_capacity(predictions.len());
    for (index, prediction) in predictions.iter().enumerate() {
        if prediction.status != PredictionStatus::Succeeded {
            return Err(format!(
                "面 {} 推理失败：{}",
                face_ids.get(index).copied().unwrap_or(0),
                prediction.failure_reason.clone().unwrap_or_else(|| "未知原因".into())
            ));
        }
        let PredictionValue::Probabilities { probs, .. } = &prediction.value else {
            return Err("面级结果缺少概率分布".into());
        };
        let (class_index, probability) = probs
            .iter()
            .enumerate()
            .fold((0usize, f32::NEG_INFINITY), |best, (i, &p)| {
                if p > best.1 { (i, p) } else { best }
            });
        let face_id = prediction
            .entity
            .topology_id
            .or_else(|| face_ids.get(index).copied())
            .ok_or_else(|| "面级结果缺少 TopologyId".to_string())?;
        out.push(AiFacePrediction {
            face_id,
            class_index,
            class_key: classes[class_index].clone(),
            label_zh: PROCESS_CLASSES[class_index].zh.to_string(),
            probability,
            probs: probs.clone(),
        });
    }
    Ok(out)
}


/// 对文档内所有已放置精确几何执行 process-gnn 推理（GUI 与无头 CLI 共用）。
pub fn evaluate_document(
    document: &cad_ir::Document,
    exact_bundle: &crate::exact_geometry::ExactGeometryBundle,
    process: aag_rs::manufacturing::RouterProcess,
    model_refs: &[cad_ir_consumer::ConsumedModelRef],
    meshes: &[cadrum::Mesh],
    runtime: &InferenceRuntime,
    scope: Option<cad_ir::GeometryId>,
    context_signature: &str,
) -> (Vec<AiGeometryResult>, Vec<AiPrediction>, Vec<String>) {
    let mut results: Vec<AiGeometryResult> = Vec::new();
    let mut predictions: Vec<AiPrediction> = Vec::new();
    let mut notes: Vec<String> = Vec::new();
    let solids_by_geometry = &exact_bundle.solids_by_geometry;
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
    for geometry_id in geometry_ids {
        if let Some(only) = scope {
            if geometry_id != only {
                continue;
            }
        }
        let model_indices: Vec<usize> = model_refs
            .iter()
            .enumerate()
            .filter_map(|(index, identity)| {
                let gid = match identity {
                    cad_ir_consumer::ConsumedModelRef::Node { geometry_id, .. }
                    | cad_ir_consumer::ConsumedModelRef::Occurrence { geometry_id, .. } => *geometry_id,
                };
                (gid == geometry_id && index < meshes.len()).then_some(index)
            })
            .collect();
        if model_indices.is_empty() {
            continue;
        }
        let caps = exact_bundle.capabilities(geometry_id);
        if caps.display_mesh_only || !caps.exact_solid {
            notes.push(format!(
                "几何 {}：精确几何能力不足（源：{}，质量：{}）；工艺图推理按 MissingInput/UnsupportedGeometry 跳过，不生成无依据预测",
                geometry_id.0,
                exact_bundle.entry(geometry_id)
                    .map(|e| format!("{:?}", e.source))
                    .unwrap_or_else(|| "none".into()),
                exact_bundle.entry(geometry_id)
                    .map(|e| e.geometry_quality.as_str())
                    .unwrap_or("missing"),
            ));
            continue;
        }
        let solids = match solids_by_geometry.get(&geometry_id) {
            Some(solids) if solids.len() == 1 => solids,
            Some(solids) => {
                notes.push(format!(
                    "几何 {}：包含 {} 个实体，当前工艺图提取仅支持单实体几何，已跳过",
                    geometry_id.0,
                    solids.len()
                ));
                continue;
            }
            None => {
                notes.push(format!("几何 {}：缺少精确 OCCT 实体，已跳过", geometry_id.0));
                continue;
            }
        };
        let solid = &solids[0];
        let graph = match graph_payload(document, geometry_id, solid) {
            Ok(graph) => graph,
            Err(error) => {
                notes.push(format!("几何 {}：{error}", geometry_id.0));
                continue;
            }
        };
        let signature = signature_of(&graph);
        let payload = match serde_json::to_value(&graph) {
            Ok(payload) => payload,
            Err(error) => {
                notes.push(format!("几何 {}：序列化工艺图失败：{error}", geometry_id.0));
                continue;
            }
        };
        let entity = PredictionEntity::for_geometry(geometry_id.0);
        let input_source = exact_bundle
            .entry(geometry_id)
            .map(|entry| match entry.source {
                crate::exact_geometry::ExactGeometrySource::CadIrBrepPayload => "cad_ir_brep_payload",
                crate::exact_geometry::ExactGeometrySource::CadIrKernelNeutral => "cad_ir_kernel_neutral",
                crate::exact_geometry::ExactGeometrySource::XdeFallback => "xde_fallback",
                crate::exact_geometry::ExactGeometrySource::DisplayMeshOnly => "display_mesh_only",
            })
            .unwrap_or("missing");
        let request = InferenceRequest::new(PredictionTask::ManufacturingProcess, entity.clone())
            .with_geometry(signature.clone())
            .with_context(context_signature)
            .with_input_source(input_source)
            .with_payload(payload, signature.clone());
        let decision = aag_rs::manufacturing::route(
            runtime,
            PredictionTask::ManufacturingProcess,
            process,
            caps.exact_solid,
            caps.face_identity_map,
            caps.distance_query,
            caps.interference_query,
            true,
        );
        if !decision.is_ready() {
            notes.push(format!(
                "几何 {}：路由未评估（{:?}）：{}",
                geometry_id.0, decision.status, decision.reason
            ));
            continue;
        }
        let model_id = decision.model_id.as_deref().expect("ready route has model");
        let cancel = InferenceRuntime::new_cancel_token();
        let outcome = runtime.run(model_id, &request, &cancel);
        let predictions_batch = match outcome {
            Ok(predictions) => predictions,
            Err(error) => {
                notes.push(format!("几何 {}：推理失败：{error}", geometry_id.0));
                continue;
            }
        };
        if predictions_batch.iter().any(|p| p.status != PredictionStatus::Succeeded) {
            let reason = predictions_batch
                .iter()
                .find(|p| p.failure_reason.is_some())
                .and_then(|p| p.failure_reason.clone())
                .unwrap_or_else(|| "推理未成功".into());
            notes.push(format!("几何 {}：{reason}", geometry_id.0));
            predictions.extend(predictions_batch);
            continue;
        }
        let faces = match to_face_predictions(&predictions_batch, &graph.face_ids) {
            Ok(faces) => faces,
            Err(error) => {
                notes.push(format!("几何 {}：{error}", geometry_id.0));
                predictions.extend(predictions_batch);
                continue;
            }
        };
        let part = match summarize_part(&predictions_batch, entity) {
            Ok(part) => Some(part),
            Err(error) => {
                notes.push(format!("几何 {}：零件级汇总失败：{error}", geometry_id.0));
                None
            }
        };
        results.push(AiGeometryResult {
            geometry_id,
            model_indices,
            face_count: graph.face_ids.len(),
            faces,
            part,
            signature,
            notes: Vec::new(),
        });
        predictions.extend(predictions_batch);
    }
    (results, predictions, notes)
}

/// 无头 CLI：`drafton --ai-report model.step output.json`。
pub fn run_cli(args: &[std::ffi::OsString]) -> Result<(), String> {
    if args.len() < 4 || args.len() > 5 {
        return Err("usage: drafton --ai-report model.step output.json [process]".into());
    }
    let model_path = PathBuf::from(&args[2]);
    let output_path = PathBuf::from(&args[3]);
    let process = match args.get(4) {
        Some(value) => aag_rs::manufacturing::RouterProcess::from_id(&value.to_string_lossy()),
        None => aag_rs::manufacturing::RouterProcess::CncMachining,
    };
    let started = std::time::Instant::now();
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
    let cad_ir_consumer::ConsumedScene { models, exact_geometries, .. } = scene;
    let model_refs: Vec<cad_ir_consumer::ConsumedModelRef> = models.iter().map(|m| m.identity).collect();
    let meshes: Vec<cadrum::Mesh> = models.iter().map(|m| m.mesh.clone()).collect();
    let exact_bundle = crate::exact_geometry::ExactGeometryBundle::build(&document, &exact_geometries);
    let root = resolve_model_root().ok_or_else(|| "未找到 AI 模型权重目录（需包含 process_gnn/weights.safetensors；可用 DRAFTON_AI_MODEL_ROOT 指定）".to_string())?;
    let runtime = builtin_runtime(root);
    let route = aag_rs::manufacturing::router::route(
        &runtime,
        PredictionTask::ManufacturingProcess,
        process,
        true,
        true,
        false,
        false,
        true,
    );
    let (results, predictions, mut notes) = evaluate_document(
        &document,
        &exact_bundle,
        process,
        &model_refs,
        &meshes,
        &runtime,
        None,
        &format!("router|process={}", process.as_id()),
    );
    let elapsed_ms = started.elapsed().as_millis() as u64;
    let geometries: Vec<serde_json::Value> = results
        .iter()
        .map(|result| {
            serde_json::json!({
                "geometry_id": result.geometry_id.0,
                "model_indices": result.model_indices,
                "face_count": result.face_count,
                "signature": result.signature,
                "part": result.part.as_ref().map(|part| serde_json::json!({
                    "class_index": part.class_index,
                    "class_key": part.class_key,
                    "label_zh": part.label_zh,
                    "probability": part.probability,
                    "probs": part.probs,
                    "derived": part.derived,
                })),
                "faces": result.faces.iter().map(|face| serde_json::json!({
                    "face_id": face.face_id,
                    "class_index": face.class_index,
                    "class_key": face.class_key,
                    "label_zh": face.label_zh,
                    "probability": face.probability,
                    "probs": face.probs,
                })).collect::<Vec<_>>(),
            })
        })
        .collect();
    let models: Vec<serde_json::Value> = runtime.registry().list().iter().map(|descriptor| {
        let status = runtime.registry().status(&descriptor.id, runtime.has_loader(&descriptor.id));
        serde_json::json!({
            "id": descriptor.id,
            "version": descriptor.version,
            "tasks": descriptor.tasks.iter().map(|t| t.key()).collect::<Vec<_>>(),
            "applicable_processes": descriptor.applicable_processes,
            "status": status.label_zh(),
            "runnable": status.is_runnable(),
            "validated": descriptor.validated,
            "weights_sha1": descriptor.weights.as_ref().and_then(|w| w.sha1.clone()),
            "notes": descriptor.notes,
        })
    }).collect();
    let unevaluated: Vec<serde_json::Value> = if route.is_ready() {
        Vec::new()
    } else {
        notes.insert(0, route.reason.clone());
        vec![serde_json::json!({
            "task": route.task.key(),
            "process": route.process.as_id(),
            "status": route.status,
            "model_id": route.model_id,
            "model_status": route.model_status.map(|s| s.label_zh()),
            "reason": route.reason,
        })]
    };
    let unified_predictions: Vec<serde_json::Value> = predictions
        .iter()
        .map(|prediction| prediction.unified_record())
        .collect();
    let report = serde_json::json!({
        "schema": "drafton.ai.evaluation.v1",
        "task": "manufacturing_process",
        "process": process.as_id(),
        "route": route,
        "unevaluated": unevaluated,
        "models": models,
        "validation_metrics": {
            "process-gnn": {
                "test_set": { "parts": 48, "faces": 1312, "source": "自建合成 9 类减材工步测试集" },
                "accuracy": 0.4367,
                "macro_f1": 0.2826,
                "majority_class_baseline": 0.399,
                "calibrated_confidence": false,
                "target_not_met": "目标 75% / 65% 未达到；仅作基线参考",
            },
        },
        "elapsed_ms": elapsed_ms,
        "exact_geometry": exact_bundle.report(),
        "notes": notes,
        "geometries": geometries,
        "predictions": unified_predictions,
    });
    let text = serde_json::to_string_pretty(&report).map_err(|e| format!("序列化失败：{e}"))?;
    std::fs::write(&output_path, text).map_err(|e| format!("写入 {} 失败：{e}", output_path.display()))?;
    let faces: usize = results.iter().map(|r| r.face_count).sum();
    println!(
        "AI_CLI model={} geometries={} faces={} elapsed_ms={} output={}",
        model_path.display(),
        results.len(),
        faces,
        elapsed_ms,
        output_path.display()
    );
    Ok(())
}

/// 离线模型资产安装与完整性检查：`drafton --ai-model-check [output.json]`。
pub fn run_model_check_cli(args: &[std::ffi::OsString]) -> Result<(), String> {
    if args.len() > 3 {
        return Err("usage: drafton --ai-model-check [output.json]".into());
    }
    let root = model_root_candidates()
        .into_iter()
        .find(|dir| aag_rs::manufacturing::manifest_path(dir).exists())
        .ok_or_else(|| "未找到 AI 模型资产清单（manufacturing/model-manifest.json）".to_string())?;
    let manifest_path = aag_rs::manufacturing::manifest_path(&root);
    let manifest = aag_rs::manufacturing::ModelManifest::load(&manifest_path)
        .map_err(|error| format!("{error:#}"))?;
    let checks = manifest.check_installed(&root);
    let installed = checks.iter().filter(|c| c.installed && c.integrity_ok).count();
    let blocked = checks.iter().filter(|c| !c.installed || !c.integrity_ok).count();
    let report = serde_json::json!({
        "schema": "drafton.ai.model-check.v1",
        "manifest": manifest_path.display().to_string(),
        "offline_runtime": manifest.offline_runtime,
        "production_requires_python": manifest.production_requires_python,
        "installed_valid": installed,
        "blocked": blocked,
        "checks": checks,
    });
    let text = serde_json::to_string_pretty(&report).map_err(|e| format!("序列化失败：{e}"))?;
    if let Some(path) = args.get(2) {
        std::fs::write(path, &text).map_err(|e| format!("写入失败：{e}"))?;
        println!("AI_MODEL_CHECK output={} installed_valid={} blocked={}", Path::new(path).display(), installed, blocked);
    } else {
        println!("{text}");
    }
    Ok(())
}

impl crate::MyCadApp {
    pub fn ai_reset_document_state(&mut self) {
        self.ai_cancel_background();
        self.ai.results.clear();
        self.ai.predictions.clear();
        self.ai.verification_statuses.clear();
        self.ai.last_input_signature.clear();
        self.ai.last_weights_version.clear();
        self.ai.triangle_colors.clear();
        self.ai.selected_face = None;
        self.ai.notes.clear();
        self.ai.last_signature.clear();
        self.ai.last_context.clear();
        self.ai.last_elapsed_ms = 0;
        self.ai.color_overlay = false;
        self.ai.report_status.clear();
        self.ai.history.clear();
        self.ai.last_pick = (None, None);
        self.ai.status = "尚未执行 AI 评估".into();
    }

    fn ai_ensure_runtime(&mut self) -> Result<(), String> {
        if self.ai.runtime.is_some() {
            return Ok(());
        }
        let root = resolve_model_root().ok_or_else(|| {
            "未找到 AI 模型权重目录（需包含 process_gnn/weights.safetensors；可用 DRAFTON_AI_MODEL_ROOT 指定）".to_string()
        })?;
        self.ai.runtime = Some(Arc::new(builtin_runtime(root.clone())));
        self.ai.model_root = Some(root);
        Ok(())
    }

    /// 从 ModelRegistry 动态获取当前所有模型状态（UI 与报告共用）。
    pub fn ai_model_statuses(&self) -> Vec<(String, aag_rs::manufacturing::ModelStatus)> {
        self.ai.runtime.as_ref()
            .map(|runtime| aag_rs::manufacturing::model_statuses(runtime))
            .unwrap_or_default()
    }

    /// 检查当前工艺下路由所选模型是否可运行，并缓存结果。
    pub fn ai_refresh_model_state(&mut self) -> bool {
        if let Some(ready) = self.ai.model_ready {
            return ready;
        }
        if let Err(message) = self.ai_ensure_runtime() {
            self.ai.model_ready = Some(false);
            self.ai.model_message = message;
            return false;
        }
        let process = aag_rs::manufacturing::process_from_dfm(self.dfm.process.as_str());
        let decision = aag_rs::manufacturing::route(
            self.ai.runtime.as_ref().expect("runtime initialized"),
            PredictionTask::ManufacturingProcess,
            process,
            true, true, true, true, true,
        );
        let ready = decision.is_ready();
        self.ai.model_ready = Some(ready);
        self.ai.model_message = decision.reason;
        ready
    }

    /// 在 DFM 分析完成后自动应用确定性制造类型候选（非 AI 预测）。
    /// 仅在候选与当前工艺不一致时切换并写一条日志，避免重复刷屏。
    pub fn ai_apply_process_candidate(&mut self) {
        let summary = match crate::dfm::dfm_manufacturing_candidate_summary(&self.dfm.results) {
            Some(summary) => summary,
            None => return,
        };
        let target = if summary.contains("确定性制造类型候选：钣金") {
            Some(dfm_rs::ManufacturingProcess::SheetMetal)
        } else if summary.contains("确定性制造类型候选：机加工") {
            Some(dfm_rs::ManufacturingProcess::CncMachining)
        } else {
            None
        };
        if let Some(process) = target {
            if self.dfm.process != process {
                self.dfm.process = process;
                self.ai.model_ready = None;
                self.ai.model_message = "工艺候选变化，模型状态待重算".into();
                self.ai_refresh_model_state();
                self.ai.status = format!(
                    "自动工艺候选（确定性几何推断）：{summary}；已切换到 {}（非 AI 预测）",
                    crate::dfm::DfmState::process_label(process)
                );
                let status = self.ai.status.clone();
                self.log(status);
            }
        }
    }

    fn ai_weights_version(&self) -> String {
        self.ai.runtime.as_ref()
            .and_then(|rt| rt.model_descriptor("process-gnn").ok())
            .and_then(|descriptor| descriptor.weights.as_ref().and_then(|w| w.sha1.clone()))
            .unwrap_or_else(|| "none".into())
    }

    /// 取消正在运行的后台评估任务。
    pub fn ai_cancel_background(&mut self) {
        if let Some(task) = self.ai.background.take() {
            task.cancel();
            self.ai.status = format!("已请求取消后台 {} 任务", task.mode.label());
            let status = self.ai.status.clone();
            self.log(status);
        }
    }

    /// 主线程轮询并行模式后台任务结果（在 eframe::App::ui 中调用）。
    pub fn poll_ai_background(&mut self, ctx: &egui::Context) {
        let Some(task) = self.ai.background.as_ref() else { return };
        let received = match task.receiver.as_ref() {
            Some(receiver) => receiver.try_recv(),
            None => {
                self.ai.background = None;
                return;
            }
        };
        match received {
            Ok(AiBackgroundMessage::Completed {
                results, predictions, notes, dfm_outcome, dfm_notes, elapsed_ms,
            }) => {
                let mode = task.mode;
                let started = task.started;
                self.ai.background = None;
                let context_signature = self.ai.context_signature();
                let dfm_note = if let Some(outcome) = dfm_outcome {
                    self.dfm.last_elapsed_ms = outcome.elapsed_ms;
                    self.dfm.results = outcome.results;
                    self.dfm.selected = None;
                    self.dfm.notes = dfm_notes;
                    let candidate = crate::dfm::dfm_manufacturing_candidate_summary(&self.dfm.results)
                        .map(|summary| format!("；{summary}"))
                        .unwrap_or_default();
                    self.dfm.status = format!(
                        "DFM 分析完成：{} 个几何 / {} 项问题（错误 {}，警告 {}）/ {} ms{candidate}",
                        self.dfm.results.len(),
                        self.dfm.total_rows(),
                        self.dfm.results.iter().map(|r| r.error_count()).sum::<usize>(),
                        self.dfm.results.iter().map(|r| r.warning_count()).sum::<usize>(),
                        self.dfm.last_elapsed_ms
                    );
                    self.ai_apply_process_candidate();
                    self.dfm_clear_selection_highlight();
                    self.dfm_rebuild_overlay();
                    format!("；后台 DFM：{}", self.dfm.status)
                } else {
                    String::new()
                };
                let _ = started;
                self.ai_apply_completed_evaluation(
                    results, predictions, notes, dfm_note, mode, &context_signature, elapsed_ms,
                );
                ctx.request_repaint();
            }
            Ok(AiBackgroundMessage::Failed(error)) => {
                self.ai.background = None;
                self.ai.status = format!("后台评估失败：{error}");
                let status = self.ai.status.clone();
                self.log(status);
                ctx.request_repaint();
            }
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(80));
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.ai.background = None;
                self.ai.status = "后台评估线程异常退出".into();
                let status = self.ai.status.clone();
                self.log(status);
            }
        }
    }

    /// 模式二：AI 与 DFM 在两个独立工作线程真实并行执行，结果分别保留。
    fn ai_start_parallel_background(
        &mut self,
        document: std::sync::Arc<cad_ir::Document>,
        scope_geometry: Option<cad_ir::GeometryId>,
        context_signature: String,
    ) {
        let dfm_inputs = match self.prepare_dfm_background_inputs() {
            Ok(inputs) => inputs,
            Err(error) => {
                self.ai.status = format!("无法启动并行 DFM 后台任务：{error}");
                let status = self.ai.status.clone();
                self.log(status);
                return;
            }
        };
        let runtime = Arc::clone(self.ai.runtime.as_ref().expect("runtime initialized"));
        let process = aag_rs::manufacturing::process_from_dfm(self.dfm.process.as_str());
        let model_refs = self.ir_model_refs.clone();
        let meshes = self.meshes.clone();
        let exact_bundle = self.ir_exact_bundle.clone();
        let cancel = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();
        let started = std::time::Instant::now();
        let cancel_ai = Arc::clone(&cancel);
        let cancel_dfm = Arc::clone(&cancel);
        let tx_coordinator = tx.clone();
        self.ai.background = Some(AiBackgroundTask {
            mode: AiMode::Parallel,
            cancel,
            receiver: Some(rx),
            started,
        });
        let _ = std::thread::Builder::new()
            .name("drafton-ai-parallel".into())
            .spawn(move || {
                let ai_thread = std::thread::Builder::new()
                    .name("drafton-ai-inference".into())
                    .spawn(move || {
                        evaluate_document(
                            &document, &exact_bundle, process, &model_refs, &meshes,
                            &runtime, scope_geometry, &context_signature,
                        )
                    });
                let dfm_thread = std::thread::Builder::new()
                    .name("drafton-dfm-parallel".into())
                    .spawn(move || {
                        if cancel_dfm.load(std::sync::atomic::Ordering::SeqCst) {
                            return None;
                        }
                        Some(execute_dfm_background(&dfm_inputs))
                    });
                let ai_result = match ai_thread {
                    Ok(handle) => handle.join(),
                    Err(error) => Err(Box::new(error) as Box<dyn std::any::Any + Send>),
                };
                let dfm_result = match dfm_thread {
                    Ok(handle) => handle.join(),
                    Err(_) => Ok(None),
                };
                let elapsed_ms = started.elapsed().as_millis();
                if cancel_ai.load(std::sync::atomic::Ordering::SeqCst) {
                    let _ = tx_coordinator.send(AiBackgroundMessage::Failed("任务已取消".into()));
                    return;
                }
                match ai_result {
                    Ok((results, predictions, notes)) => {
                        let _ = tx_coordinator.send(AiBackgroundMessage::Completed {
                            results,
                            predictions,
                            notes,
                            dfm_outcome: dfm_result.ok().flatten(),
                            dfm_notes: Vec::new(),
                            elapsed_ms,
                        });
                    }
                    Err(_) => {
                        let _ = tx_coordinator.send(AiBackgroundMessage::Failed("AI 推理线程异常退出".into()));
                    }
                }
            });
    }

    fn ai_apply_completed_evaluation(
        &mut self,
        results: Vec<AiGeometryResult>,
        predictions: Vec<AiPrediction>,
        notes: Vec<String>,
        dfm_note: String,
        mode: AiMode,
        context_signature: &str,
        elapsed_ms: u128,
    ) {
        let face_total: usize = results.iter().map(|r| r.face_count).sum();
        self.ai.results = results;
        self.ai.predictions = predictions;
        self.ai.notes = notes;
        self.ai.selected_face = None;
        self.ai.last_signature = self
            .ai
            .results
            .iter()
            .map(|r| r.signature.clone())
            .collect::<Vec<_>>()
            .join("|");
        self.ai.last_context = context_signature.to_string();
        self.ai.last_input_signature = AiState::input_signature(&self.ir_exact_bundle);
        self.ai.last_weights_version = self.ai_weights_version();
        self.ai.last_elapsed_ms = elapsed_ms;
        let weights_version = self.ai.last_weights_version.clone();
        // 仅按 DFM 证据映射更新验证状态，不覆盖 AI 预测与 DFM 结果本身。
        self.ai.verification_statuses = self
            .ai_comparison_rows()
            .into_iter()
            .map(|row| {
                let status = match row.status_key {
                    "evidence_supported" => VerificationStatus::EvidenceSupported,
                    "evidence_conflict" => VerificationStatus::EvidenceConflict,
                    "not_applicable" => VerificationStatus::NotApplicable,
                    "not_verifiable" => VerificationStatus::NotVerifiable,
                    _ => VerificationStatus::NotEvaluated,
                };
                (row.geometry_id, status)
            })
            .collect();
        for prediction in &mut self.ai.predictions {
            if let Some((_, status)) = self.ai.verification_statuses.iter().find(|(gid, _)| *gid == prediction.entity.geometry_id.unwrap_or(u64::MAX)) {
                prediction.verification_status = *status;
            }
        }
        self.ai.history.push(AiSnapshot {
            sequence: self.ai.history.len() + 1,
            mode,
            conditions: self.ai.conditions_summary(),
            weights_version,
            elapsed_ms: self.ai.last_elapsed_ms,
            geometry_count: self.ai.results.len(),
            face_count: face_total,
            parts: self
                .ai
                .results
                .iter()
                .filter_map(|r| r.part.as_ref().map(|p| (r.geometry_id.0, p.label_zh.clone(), p.probability)))
                .collect(),
        });
        if self.ai.history.len() > 8 {
            self.ai.history.remove(0);
        }
        self.ai.status = format!(
            "AI 评估完成（{}）：{} 个几何 / {} 个面 / {} ms{}。模型 process-gnn，面级准确率 0.4367、macro-F1 0.2826，仅作基线参考",
            mode.label(),
            self.ai.results.len(),
            face_total,
            self.ai.last_elapsed_ms,
            dfm_note
        );
        let status = self.ai.status.clone();
        self.log(status);
        self.ai_rebuild_overlay();
        self.ai.show_window = true;
    }

    /// 执行一次完整 AI 评估：按分析模式与范围对已放置精确几何提取工艺图并用路由选定的模型推理。
    pub fn ai_run_evaluation(&mut self) {
        let started = std::time::Instant::now();
        if let Some(task) = self.ai.background.as_ref() {
            if task.cancel.load(std::sync::atomic::Ordering::SeqCst) {
                self.ai.background = None;
            } else {
                self.ai.status = format!("{} 后台任务运行中，请等待完成或取消", task.mode.label());
                return;
            }
        }
        if !self.ai_refresh_model_state() {
            let message = self.ai.model_message.clone();
            self.ai.status = message.clone();
            self.log(message);
            return;
        }
        let context_signature = self.ai.context_signature();
        let input_signature = AiState::input_signature(&self.ir_exact_bundle);
        let weights_version = self.ai_weights_version();
        // 模式四：复用已有结果；必须核对制造条件、输入几何版本与权重版本。
        if self.ai.mode == AiMode::Reuse
            && !self.ai.results.is_empty()
            && self.ai.last_context == context_signature
            && self.ai.last_input_signature == input_signature
            && self.ai.last_weights_version == weights_version
        {
            let faces: usize = self.ai.results.iter().map(|r| r.face_count).sum();
            self.ai.status = format!(
                "复用已有 AI 结果：{} 个几何 / {} 个面（条件、输入几何与权重版本 {} 一致；DFM 已有 {} 个几何结果）",
                self.ai.results.len(),
                faces,
                weights_version,
                self.dfm.results.len()
            );
            let status = self.ai.status.clone();
            self.log(status);
            self.ai_rebuild_overlay();
            return;
        }
        let Some(document) = self.ir_document.clone() else {
            self.ai.status = "AI 评估需要 CAD-IR 精确 B-Rep：请通过“导入”路线载入模型（当前文档没有 IR 拓扑）".into();
            self.log(self.ai.status.clone());
            return;
        };
        let scope_geometry = match self.ai.scope {
            AiScope::All => None,
            AiScope::Selected => match self.selected_model.and_then(|index| self.ir_model_refs.get(index)) {
                Some(cad_ir_consumer::ConsumedModelRef::Node { geometry_id, .. })
                | Some(cad_ir_consumer::ConsumedModelRef::Occurrence { geometry_id, .. }) => Some(*geometry_id),
                None => {
                    self.ai.status =
                        "分析范围为“选中模型所在几何”，但结构树尚未选中模型；请先选中零件，或将分析范围改为全部几何".into();
                    self.log(self.ai.status.clone());
                    return;
                }
            },
        };
        // 模式二：AI 与 DFM 在两个独立后台线程真实并行执行。
        if self.ai.mode == AiMode::Parallel {
            self.ai_start_parallel_background(document, scope_geometry, context_signature);
            self.ai.status = "AI 与 DFM 并行后台任务已启动（两个独立工作线程）…".into();
            let status = self.ai.status.clone();
            self.log(status);
            return;
        }
        // 模式一：纯 AI 预测，禁止自动运行任何 DFM 规则。
        let mut dfm_note = String::new();
        if self.ai.mode == AiMode::CrossValidate && !self.ai.results.is_empty() && self.ai.enable_dfm_cross_check {
            // 按需交叉验证只在已有 AI 预测且用户开启时触发确定性 DFM。
            self.dfm_run_analysis();
            dfm_note = format!("；DFM 确定性验证：{}", self.dfm.status);
        }
        let (results, predictions, notes) = {
            let runtime = self.ai.runtime.as_ref().expect("runtime initialized");
            evaluate_document(
                &document,
                &self.ir_exact_bundle,
                aag_rs::manufacturing::process_from_dfm(self.dfm.process.as_str()),
                &self.ir_model_refs,
                &self.meshes,
                runtime,
                scope_geometry,
                &context_signature,
            )
        };
        // 模式三：AI 后按需 DFM 交叉验证（首次评估时基于刚产生的 AI 结果触发）。
        if self.ai.mode == AiMode::CrossValidate
            && !results.is_empty()
            && self.ai.enable_dfm_cross_check
            && dfm_note.is_empty()
        {
            self.dfm_run_analysis();
            dfm_note = format!("；DFM 确定性验证：{}", self.dfm.status);
        }
        self.ai_apply_completed_evaluation(
            results, predictions, notes, dfm_note, self.ai.mode, &context_signature, started.elapsed().as_millis(),
        );
    }

    /// 按当前面级结果重建 AI 三角面着色（与 DFM 着色互相独立，AI 着色开启时优先显示）。
    pub fn ai_rebuild_overlay(&mut self) {
        self.ai.triangle_colors.clear();
        if self.ai.color_overlay {
            let results = self.ai.results.clone();
            for result in &results {
                let mut face_colors: HashMap<u64, [f32; 3]> = HashMap::new();
                for face in &result.faces {
                    face_colors.insert(face.face_id, process_srgb(face.class_index));
                }
                if face_colors.is_empty() {
                    continue;
                }
                for &model_index in &result.model_indices {
                    let Some(mesh) = self.meshes.get(model_index) else { continue };
                    let exact = self.ir_exact_geometries.iter().find(|exact| {
                        exact.geometry_id == result.geometry_id
                            && exact.viewport_model_index == Some(model_index)
                    });
                    let mut tri_faces = triangle_cad_face_ids(
                        self.ir_document.as_deref(),
                        exact,
                        mesh,
                        result.geometry_id,
                    );
                    if tri_faces.is_empty() && mesh.face_ids.len() == mesh.indices.len() / 3 {
                        // 回退：视口使用源网格且 CAD-IR 无 triangle_face_map 时，经 OCCT 面映射反查 CAD-IR 面 ID。
                        if let Some(exact) = exact {
                            tri_faces = mesh
                                .face_ids
                                .iter()
                                .map(|occt| exact.source_face_from_occt(*occt).map(|id| id.0))
                                .collect();
                        }
                    }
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
                        self.ai.triangle_colors.insert(model_index, map);
                    }
                }
            }
        }
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
    }

    pub fn ai_set_overlay(&mut self, enabled: bool) {
        self.ai.color_overlay = enabled;
        self.ai_rebuild_overlay();
        if enabled {
            let count: usize = self.ai.triangle_colors.values().map(|m| m.len()).sum();
            self.status = format!("AI 面级工艺着色：{} 个三角形已着色", count);
        } else {
            self.status = "AI 面级工艺着色已关闭".into();
        }
    }

    pub fn ai_clear_highlights(&mut self) {
        self.ai.color_overlay = false;
        self.ai.triangle_colors.clear();
        self.ai.selected_face = None;
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = "已清除 AI 着色与选择".into();
    }

    /// 生成 AI 评估 JSON 报告值（GUI 导出与综合报告共用）。
    pub fn ai_report_json(&self) -> serde_json::Value {
        let total_faces: usize = self.ai.results.iter().map(|r| r.face_count).sum();
        let mut class_counts = vec![0usize; PROCESS_CLASSES.len()];
        for result in &self.ai.results {
            for face in &result.faces {
                if let Some(slot) = class_counts.get_mut(face.class_index) {
                    *slot += 1;
                }
            }
        }
        let class_distribution: Vec<serde_json::Value> = class_counts
            .iter()
            .enumerate()
            .map(|(index, count)| {
                serde_json::json!({
                    "class_index": index,
                    "class_key": class_keys()[index],
                    "label_zh": PROCESS_CLASSES[index].zh,
                    "face_count": count,
                    "ratio": if total_faces > 0 { *count as f32 / total_faces as f32 } else { 0.0 },
                })
            })
            .collect();
        let geometries: Vec<serde_json::Value> = self
            .ai
            .results
            .iter()
            .map(|result| {
                let parts = result.part.as_ref().map(|part| {
                    serde_json::json!({
                        "class_index": part.class_index,
                        "class_key": part.class_key,
                        "label_zh": part.label_zh,
                        "probability": part.probability,
                        "probs": part.probs,
                        "derived": part.derived,
                    })
                });
                let faces: Vec<serde_json::Value> = result
                    .faces
                    .iter()
                    .map(|face| {
                        serde_json::json!({
                            "face_id": face.face_id,
                            "class_index": face.class_index,
                            "class_key": face.class_key,
                            "label_zh": face.label_zh,
                            "probability": face.probability,
                            "probs": face.probs,
                        })
                    })
                    .collect();
                serde_json::json!({
                    "geometry_id": result.geometry_id.0,
                    "model_indices": result.model_indices,
                    "face_count": result.face_count,
                    "signature": result.signature,
                    "part": parts,
                    "faces": faces,
                    "notes": result.notes,
                })
            })
            .collect();
        let cross_validation: Vec<serde_json::Value> = self
            .ai_comparison_rows()
            .iter()
            .map(|row| {
                serde_json::json!({
                    "geometry_id": row.geometry_id,
                    "status": row.status_key,
                    "status_label": row.status_label,
                    "ai": row.ai_text,
                    "dfm": row.dfm_text,
                    "detail": row.detail,
                })
            })
            .collect();
        let history: Vec<serde_json::Value> = self
            .ai
            .history
            .iter()
            .map(|snapshot| {
                serde_json::json!({
                    "sequence": snapshot.sequence,
                    "mode": snapshot.mode.key(),
                    "mode_label": snapshot.mode.label(),
                    "conditions": snapshot.conditions,
                    "weights_version": snapshot.weights_version,
                    "elapsed_ms": snapshot.elapsed_ms,
                    "geometry_count": snapshot.geometry_count,
                    "face_count": snapshot.face_count,
                    "parts": snapshot.parts.iter().map(|(gid, label, prob)| serde_json::json!({
                        "geometry_id": gid,
                        "label_zh": label,
                        "probability": prob,
                    })).collect::<Vec<_>>(),
                })
            })
            .collect();
        let models: Vec<serde_json::Value> = self.ai.runtime.as_ref()
            .map(|runtime| runtime.registry().list().iter().map(|descriptor| {
                let status = runtime.registry().status(&descriptor.id, runtime.has_loader(&descriptor.id));
                serde_json::json!({
                    "id": descriptor.id,
                    "version": descriptor.version,
                    "tasks": descriptor.tasks.iter().map(|task| task.key()).collect::<Vec<_>>(),
                    "applicable_processes": descriptor.applicable_processes,
                    "status": status.label_zh(),
                    "runnable": status.is_runnable(),
                    "validated": descriptor.validated,
                    "weights_sha1": descriptor.weights.as_ref().and_then(|w| w.sha1.clone()),
                    "notes": descriptor.notes,
                })
            }).collect())
            .unwrap_or_default();
        let unevaluated: Vec<serde_json::Value> = models.iter()
            .filter(|model| model["runnable"] != true)
            .map(|model| serde_json::json!({
                "id": model["id"],
                "task": model["tasks"],
                "reason": format!("{}：{}", model["status"], model["notes"]),
            }))
            .collect();
        let active_process = aag_rs::manufacturing::process_from_dfm(self.dfm.process.as_str());
        let unified_predictions: Vec<serde_json::Value> = self
            .ai
            .predictions
            .iter()
            .map(|prediction| prediction.unified_record())
            .collect();
        let verification_statuses: Vec<serde_json::Value> = self
            .ai
            .verification_statuses
            .iter()
            .map(|(geometry_id, status)| serde_json::json!({
                "geometry_id": geometry_id,
                "status": status.key(),
                "status_label": status.label_zh(),
            }))
            .collect();
        serde_json::json!({
            "schema": "drafton.ai.evaluation.v1",
            "task": "manufacturing_process",
            "process": active_process.as_id(),
            "models": models,
            "validation_metrics": {
                "process-gnn": {
                    "test_set": { "parts": 48, "faces": 1312, "source": "自建合成 9 类减材工步测试集" },
                    "accuracy": 0.4367,
                    "macro_f1": 0.2826,
                    "majority_class_baseline": 0.399,
                    "calibrated_confidence": false,
                    "target_not_met": "目标 75% / 65% 未达到；仅作基线参考",
                },
            },
            "exact_geometry": self.ir_exact_bundle.report(),
            "evaluation": {
                "mode": self.ai.mode.key(),
                "mode_label": self.ai.mode.label(),
                "scope": match self.ai.scope { AiScope::All => "all", AiScope::Selected => "selected" },
                "conditions": self.ai.conditions_json(),
                "context_signature": self.ai.context_signature(),
                "input_signature": self.ai.last_input_signature,
                "weights_version": self.ai.last_weights_version,
                "status": self.ai.status,
                "elapsed_ms": self.ai.last_elapsed_ms,
                "background_running": self.ai.background.is_some(),
            },
            "summary": {
                "geometry_count": self.ai.results.len(),
                "face_count": total_faces,
                "class_distribution": class_distribution,
                "process_candidates": self.ai.results.iter().filter_map(|result| result.part.as_ref().map(|part| serde_json::json!({
                    "geometry_id": result.geometry_id.0,
                    "label_zh": part.label_zh,
                    "class_key": part.class_key,
                    "probability": part.probability,
                    "derived": part.derived,
                }))).collect::<Vec<_>>(),
                "dfm_result_geometries": self.dfm.results.len(),
            },
            "notes": self.ai.notes,
            "geometries": geometries,
            "predictions": unified_predictions,
            "verification_statuses": verification_statuses,
            "cross_validation": cross_validation,
            "history": history,
            "unevaluated": unevaluated,
        })
    }

    /// 导出 AI 评估 JSON 报告（含制造条件、面级统计、交叉验证与隔离任务清单）。
    pub fn ai_export_report(&mut self, path: &Path) {
        let report = self.ai_report_json();
        match serde_json::to_string_pretty(&report) {
            Ok(text) => match std::fs::write(path, text) {
                Ok(()) => {
                    self.ai.report_status = format!("AI 报告已导出：{}", path.display());
                    self.status = self.ai.report_status.clone();
                }
                Err(error) => {
                    self.ai.report_status = format!("AI 报告导出失败：{error}");
                    self.status = self.ai.report_status.clone();
                }
            },
            Err(error) => {
                self.ai.report_status = format!("AI 报告序列化失败：{error}");
                self.status = self.ai.report_status.clone();
            }
        }
    }

    /// 导出综合制造分析报告：AI 报告与 DFM 报告分节合并，各自保留、互不覆盖。
    pub fn ai_export_combined_report(&mut self, path: &Path) {
        let ai_report = self.ai_report_json();
        let dfm_report = if self.dfm.results.is_empty() {
            serde_json::json!({ "status": "无 DFM 分析结果", "results": [] })
        } else {
            match self.dfm.build_context() {
                Ok(context) => {
                    let model_names: Vec<String> = self.models.iter().map(|m| m.name.clone()).collect();
                    let model_hierarchies: Vec<Vec<String>> = self.models.iter().map(|m| m.hierarchy.clone()).collect();
                    let rule_info = crate::dfm::ReportRuleInfo {
                        rule_set_name: self.dfm.rule_set.as_ref().map(|s| s.name.clone()),
                        rule_set_imported: self.dfm.rule_set_imported,
                        disabled_rules: {
                            let mut ids: Vec<String> = self.dfm.disabled_rules.iter().cloned().collect();
                            ids.sort();
                            ids
                        },
                    };
                    let document_path = self.current_file.as_ref().map(|p| p.display().to_string());
                    crate::dfm::build_report_json(
                        document_path.as_deref(),
                        self.dfm.last_elapsed_ms,
                        &context,
                        &rule_info,
                        &self.dfm.results,
                        &model_names,
                        &model_hierarchies,
                        &self.dfm.notes,
                        Some(&self.ir_exact_bundle),
                    )
                }
                Err(error) => serde_json::json!({ "error": format!("DFM 配置无效：{error}") }),
            }
        };
        let combined = serde_json::json!({
            "schema": "drafton.manufacturing-analysis.v1",
            "note": "AI 预测与 DFM 确定性结果分别保留、互不覆盖；本文件按需合并两类报告。",
            "ai": ai_report,
            "dfm": dfm_report,
        });
        match serde_json::to_string_pretty(&combined) {
            Ok(text) => match std::fs::write(path, text) {
                Ok(()) => {
                    self.ai.report_status = format!("综合制造分析报告已导出：{}", path.display());
                    self.status = self.ai.report_status.clone();
                }
                Err(error) => {
                    self.ai.report_status = format!("综合报告导出失败：{error}");
                    self.status = self.ai.report_status.clone();
                }
            },
            Err(error) => {
                self.ai.report_status = format!("综合报告序列化失败：{error}");
                self.status = self.ai.report_status.clone();
            }
        }
    }

    /// AI 预测与 DFM 确定性结果的逐几何对照状态（6.4 的七种状态）。
pub fn ai_comparison_rows(&self) -> Vec<AiComparisonRow> {
        let mut ids: Vec<u64> = Vec::new();
        for result in &self.ai.results {
            ids.push(result.geometry_id.0);
        }
        for result in &self.dfm.results {
            if !ids.contains(&result.geometry_id.0) {
                ids.push(result.geometry_id.0);
            }
        }
        ids.sort_unstable();
        let mut rows = Vec::new();
        for gid in ids {
            let ai = self.ai.results.iter().find(|r| r.geometry_id.0 == gid);
            let dfm = self.dfm.results.iter().find(|r| r.geometry_id.0 == gid);
            let ai_text = ai
                .map(|result| match &result.part {
                    Some(part) => format!("{}（{:.1}%，派生）", part.label_zh, part.probability * 100.0),
                    None => format!("{} 个面已分类（无零件级汇总）", result.faces.len()),
                })
                .unwrap_or_else(|| "未评估".into());
            let dfm_text = dfm
                .map(|result| {
                    format!(
                        "{} 项（错误 {}，警告 {}）",
                        result.rows.len(),
                        result.error_count(),
                        result.warning_count()
                    )
                })
                .unwrap_or_else(|| "无结果".into());
            let cross_enabled = self.ai.enable_dfm_cross_check && self.ai.mode != AiMode::PureAi;
            let (status_key, status_label, detail): (&'static str, &'static str, String) = match (ai, dfm) {
                (None, None) => ("not_evaluated", "未评估", "AI 与 DFM 均无该几何结果".into()),
                (Some(_), None) => {
                    if cross_enabled {
                        (
                            "not_verifiable",
                            "不具备验证条件",
                            "尚无该几何的 DFM 确定性结果：可执行 DFM 分析后复核".into(),
                        )
                    } else {
                        (
                            "ai_prediction",
                            "AI预测",
                            "纯 AI 模式或未启用 DFM 交叉验证：仅保留 AI 预测，不做确定性验证".into(),
                        )
                    }
                }
                (None, Some(_)) => (
                    "not_evaluated",
                    "未评估",
                    "AI 未产生该几何结果（例如非单实体 B-Rep、缺少精确实体或提取失败）".into(),
                ),
                (Some(ai_result), Some(dfm_result)) => {
                    let process = crate::dfm::DfmState::process_label(self.dfm.process);
                    let ai_classes: Vec<&str> = ai_result
                        .faces
                        .iter()
                        .map(|face| face.class_key.as_str())
                        .collect();
                    let note_prefix = format!("Geometry {} Quiddity", gid);
                    let skipped = self.dfm.notes.iter().any(|note| {
                        note.starts_with(&note_prefix)
                            && (note.contains("跳过加工特征识别") || note.contains("识别失败"))
                    });
                    let dfm_feature_kinds: Vec<_> = dfm_result
                        .features
                        .iter()
                        .map(|feature| feature.kind)
                        .collect();
                    let (status_key, status_label, detail) = evidence_comparison(
                        &ai_classes,
                        &dfm_feature_kinds,
                        self.dfm.process,
                        cross_enabled,
                        skipped,
                    );
                    let dfm_context = format!(
                        "DFM 按「{process}」报告错误 {}、警告 {}（仅作独立风险信息，不作为 AI 预测真伪依据）",
                        dfm_result.error_count(),
                        dfm_result.warning_count()
                    );
                    (status_key, status_label, format!("{detail}；{dfm_context}"))
                }
            };
            rows.push(AiComparisonRow {
                geometry_id: gid,
                status_key,
                status_label,
                ai_text,
                dfm_text,
                detail,
            });
        }
        rows
    }

    fn ai_pick(&mut self, geometry_id: cad_ir::GeometryId, face_id: u64) {
        self.ai.selected_face = Some((geometry_id, face_id));
        // 反向同步结构树与三维视口选择：仅按真实面映射定位，不做猜测性选面。
        let mut viewport_synced = false;
        if let Some(result) = self.ai.results.iter().find(|r| r.geometry_id == geometry_id) {
            if let Some(&model_index) = result.model_indices.first() {
                self.selected_model = Some(model_index);
                if let Some(mesh) = self.meshes.get(model_index) {
                    let exact = self.ir_exact_geometries.iter().find(|exact| {
                        exact.geometry_id == geometry_id
                            && exact.viewport_model_index == Some(model_index)
                    });
                    let tri_faces = triangle_cad_face_ids(
                        self.ir_document.as_deref(),
                        exact,
                        mesh,
                        geometry_id,
                    );
                    for (tri, cad) in tri_faces.iter().enumerate() {
                        if *cad == Some(face_id) {
                            if let Some(viewport_face) = mesh.face_ids.get(tri).copied() {
                                self.selected_face = Some(viewport_face);
                                viewport_synced = true;
                                break;
                            }
                        }
                    }
                }
                self.ai.last_pick = (self.selected_model, self.selected_face);
            }
        }
        self.status = format!(
            "AI 选中 Face {}（几何 {}，已同步结构树{}）",
            face_id,
            geometry_id.0,
            if viewport_synced { "与三维视口" } else { "" }
        );
    }

    // ----- 第七阶段：AI 评估预测 Ribbon --------------------------------------

    pub fn ai_ribbon(&mut self, ui: &mut egui::Ui) {
        if self.ai.model_ready.is_none() {
            self.ai_refresh_model_state();
        }
        let has_document = self.ir_document.is_some();
        let model_ready = self.ai.model_ready == Some(true);
        let has_results = !self.ai.results.is_empty();
        let has_dfm = !self.dfm.results.is_empty();
        let color_on = self.ai.color_overlay;
        crate::ribbon_group(ui, "综合评估", |ui| {
            ui.horizontal(|ui| {
                let run_tip = if !has_document {
                    "未加载 CAD-IR 精确 B-Rep：请先通过“导入”路线载入模型（点击后仍会给出明确提示）".to_string()
                } else if !model_ready {
                    format!("当前工艺无可用权重，点击后给出 NotEvaluated 原因：{}", self.ai.model_message)
                } else {
                    format!(
                        "按当前设置执行评估（{}；范围：{}）。设置：{}",
                        self.ai.mode.label(),
                        self.ai.scope.label(),
                        if self.ai.process_condition.trim().is_empty() && self.ai.material.trim().is_empty() && self.ai.equipment.trim().is_empty() {
                            "制造条件未填写（可选）".to_string()
                        } else {
                            self.ai.conditions_summary()
                        }
                    )
                };
                // Never grey out: even when the current process has no registered
                // weights, clicking reports the exact NotEvaluated reason instead
                // of leaving the user with a dead button.
                if crate::ribbon_button(ui, "▶\n开始评估", &run_tip) {
                    self.ai_run_evaluation();
                }
                if crate::ribbon_button(ui, "◈\n模型管理", "分析模式、范围、制造条件、模型权重状态与适用范围") {
                    self.ai.show_settings = true;
                }
                if let Some(task) = self.ai.background.as_ref() {
                    ui.label(format!("后台任务：{} 运行中", task.mode.label()));
                } else {
                    ui.label(format!("任务状态：{}", self.ai.mode.label()));
                }
                if crate::ribbon_button_state(ui, "取消任务", "取消正在运行的后台 AI/DFM 评估任务", self.ai.background.is_some()) {
                    self.ai_cancel_background();
                }
            });
        });
        ui.separator();
        crate::ribbon_group(ui, "制造工艺", |ui| {
            ui.horizontal(|ui| {
                if crate::ribbon_button(
                    ui,
                    if self.ai.view_mode == AiViewMode::Summary && has_results { "✓\n工艺推荐" } else { " \n工艺推荐" },
                    "显示零件级推荐工艺（面级概率均值派生汇总）",
                ) {
                    self.ai.view_mode = AiViewMode::Summary;
                    self.ai.show_window = true;
                    if !has_results {
                        self.ai.status = format!("尚无 AI 工艺推荐结果：{}", self.ai.model_message);
                        self.log(self.ai.status.clone());
                    }
                }
                if crate::ribbon_button(
                    ui,
                    if self.ai.view_mode == AiViewMode::Faces { "✓\n面级工艺" } else { " \n面级工艺" },
                    "显示每个面的工艺类别与 9 类概率分布",
                ) {
                    self.ai.view_mode = AiViewMode::Faces;
                    self.ai.show_window = true;
                    if !has_results {
                        self.ai.status = format!("尚无 AI 面级预测结果：{}", self.ai.model_message);
                        self.log(self.ai.status.clone());
                    }
                }
                if crate::ribbon_button(
                    ui,
                    if color_on { "✓\n工艺着色" } else { " \n工艺着色" },
                    "按面级工艺着色（9 类固定配色；与 DFM 着色独立）",
                ) {
                    if has_results {
                        self.ai_set_overlay(!color_on);
                    } else {
                        self.ai.status = format!("尚无 AI 面级结果可着色：{}", self.ai.model_message);
                        self.log(self.ai.status.clone());
                    }
                }
            });
        });
        ui.separator();
        let statuses = self.ai_model_statuses();
        let status_of = |id: &str| -> (String, bool) {
            statuses.iter().find(|(key, _)| key == id)
                .map(|(_, status)| (status.label_zh().to_string(), status.is_runnable()))
                .unwrap_or_else(|| ("未注册".into(), false))
        };
        crate::ribbon_group(ui, "制造可行性", |ui| {
            ui.horizontal(|ui| {
                for (caption, id) in [
                    ("折弯评估", "bendfm-feasibility"),
                    ("碰撞预测", "bendfm-tool-collision"),
                    ("展开评估", "bendfm-unfold-overlap"),
                ] {
                    let (status, runnable) = status_of(id);
                    let tip = format!("{id}：{status}（点击可查看权重/适用范围；不伪造预测）");
                    let label = format!(" \n{caption}");
                    if crate::ribbon_button(ui, &label, &tip) {
                        if runnable && has_document {
                            self.ai_run_evaluation();
                        } else {
                            self.ai.status = format!(
                                "{caption}（{id}）：{status}；当前工艺 {} 无可用权重，未执行预测（详见“模型管理”）",
                                crate::dfm::DfmState::process_label(self.dfm.process)
                            );
                            let status = self.ai.status.clone();
                            self.log(status);
                        }
                    }
                }
            });
        });
        ui.separator();
        crate::ribbon_group(ui, "制造性能", |ui| {
            ui.horizontal(|ui| {
                for (caption, id) in [
                    ("CNC时间", "virl-cnc-time"),
                    ("增材时间", "virl-additive-time"),
                    ("残余应力", "virl-residual-stress"),
                    ("铺粉风险", "virl-recoat-collision"),
                ] {
                    let (status, runnable) = status_of(id);
                    let tip = format!("{id}：{status}（点击可查看权重/适用范围；不伪造预测）");
                    let label = format!(" \n{caption}");
                    if crate::ribbon_button(ui, &label, &tip) {
                        if runnable && has_document {
                            self.ai_run_evaluation();
                        } else {
                            self.ai.status = format!(
                                "{caption}（{id}）：{status}；当前工艺 {} 无可用权重，未执行预测（详见“模型管理”）",
                                crate::dfm::DfmState::process_label(self.dfm.process)
                            );
                            let status = self.ai.status.clone();
                            self.log(status);
                        }
                    }
                }
            });
        });
        ui.separator();
        crate::ribbon_group(ui, "结果管理", |ui| {
            ui.horizontal(|ui| {
                if crate::ribbon_button(ui, " \n评估结果", "打开 AI 评估结果窗口（零件级 / 面级结果）") {
                    self.ai.view_mode = AiViewMode::Summary;
                    self.ai.show_window = true;
                    if !has_results {
                        self.ai.status = format!("尚无 AI 评估结果：{}", self.ai.model_message);
                        self.log(self.ai.status.clone());
                    }
                }
                if crate::ribbon_button(
                    ui,
                    if self.ai.view_mode == AiViewMode::Compare { "✓\n结果对比" } else { " \n结果对比" },
                    "对比 AI 预测与 DFM 确定性结果（AI 不覆盖 DFM 结论）",
                ) {
                    self.ai.view_mode = AiViewMode::Compare;
                    self.ai.show_window = true;
                    if !has_results && !has_dfm {
                        self.ai.status = "尚无 AI/DFM 结果可对比：请先执行 DFM 分析或 AI 评估".into();
                        self.log(self.ai.status.clone());
                    }
                }
                if crate::ribbon_button(
                    ui,
                    if self.ai.view_mode == AiViewMode::History { "✓\n历史记录" } else { " \n历史记录" },
                    "查看历次 AI 评估快照（不同制造条件 / 模型版本并列展示，不做无条件排名）",
                ) {
                    self.ai.view_mode = AiViewMode::History;
                    self.ai.show_window = true;
                    if self.ai.history.is_empty() {
                        self.ai.status = "尚无历史快照：完成一次 AI 评估后自动记录".into();
                        self.log(self.ai.status.clone());
                    }
                }
                if crate::ribbon_button(ui, " \n清除高亮", "清除 AI 着色与面选择") {
                    self.ai_clear_highlights();
                }
                if crate::ribbon_button(
                    ui,
                    " \n导出报告",
                    "导出 JSON 报告：模型信息、制造条件、面级统计、交叉验证、历次快照与隔离任务",
                ) {
                    if !has_results {
                        self.ai.status = format!("尚无 AI 结果可导出：{}", self.ai.model_message);
                        self.log(self.ai.status.clone());
                    } else if let Some(path) = rfd::FileDialog::new()
                        .add_filter("AI 评估报告 (JSON)", &["json"])
                        .set_file_name("ai-report.json")
                        .save_file()
                    {
                        self.ai_export_report(&path);
                    }
                }
            });
        });
    }

    // ----- 第八阶段：右侧属性栏与三维交互 ----------------------------------------

    /// 三维拾取同步：点击三维面时，把视口面映射回 CAD-IR Face ID 并定位 AI 面级工艺。
    pub fn ai_sync_pick(&mut self) {
        let pick = (self.selected_model, self.selected_face);
        if pick == self.ai.last_pick {
            return;
        }
        self.ai.last_pick = pick;
        let (Some(model_index), Some(viewport_face)) = pick else { return };
        let Some(result) = self
            .ai
            .results
            .iter()
            .find(|result| result.model_indices.contains(&model_index))
            .cloned()
        else {
            return;
        };
        let Some(mesh) = self.meshes.get(model_index) else { return };
        let exact = self.ir_exact_geometries.iter().find(|exact| {
            exact.geometry_id == result.geometry_id && exact.viewport_model_index == Some(model_index)
        });
        let tri_faces = triangle_cad_face_ids(
            self.ir_document.as_deref(),
            exact,
            mesh,
            result.geometry_id,
        );
        let mut cad_face: Option<u64> = None;
        if !tri_faces.is_empty() {
            for (tri, face) in tri_faces.iter().enumerate() {
                if face.is_some() && mesh.face_ids.get(tri).copied() == Some(viewport_face) {
                    cad_face = *face;
                    break;
                }
            }
        }
        if cad_face.is_none() {
            if let Some(exact) = exact {
                cad_face = exact.source_face_from_occt(viewport_face).map(|id| id.0);
            }
        }
        if let Some(face_id) = cad_face {
            if let Some(face) = result.faces.iter().find(|face| face.face_id == face_id) {
                self.ai.selected_face = Some((result.geometry_id, face_id));
                self.status = format!(
                    "AI 面级工艺：几何 {} / Face {} → {}（{:.1}%）",
                    result.geometry_id.0,
                    face_id,
                    face.label_zh,
                    face.probability * 100.0
                );
            }
        }
    }

    pub fn ai_properties_panel(&mut self, ui: &mut egui::Ui) {
        self.ai_sync_pick();
        let selected_geometry = self.selected_model.and_then(|index| {
            self.ir_model_refs.get(index).map(|identity| match identity {
                cad_ir_consumer::ConsumedModelRef::Node { geometry_id, .. }
                | cad_ir_consumer::ConsumedModelRef::Occurrence { geometry_id, .. } => *geometry_id,
            })
        });
        if self.ai.model_ready.is_none() {
            self.ai_refresh_model_state();
        }
        let model_ready = self.ai.model_ready == Some(true);
        egui::CollapsingHeader::new("AI 评估预测").default_open(true).show(ui, |ui| {
            ui.label(egui::RichText::new(&self.ai.status).size(11.0));
            ui.label(
                egui::RichText::new(if model_ready {
                    format!("模型：process-gnn｜{}", self.ai.model_message)
                } else {
                    self.ai.model_message.clone()
                })
                .size(11.0)
                .weak(),
            );
            if let Some(candidate) = crate::dfm::dfm_manufacturing_candidate_summary(&self.dfm.results) {
                ui.label(egui::RichText::new(candidate).size(11.0).weak());
            }
            if self.ai.results.is_empty() {
                let empty_hint = if !model_ready {
                    "无 AI 预测结果：当前工艺没有已注册且可用的模型；按模型适用边界报告 NotEvaluated，不回退到不适用模型，也不以 DFM 规则结果代替 AI 预测。"
                } else {
                    "尚无 AI 评估结果：需要 CAD-IR 精确 B-Rep（经“导入”路线载入），并在“AI 评估预测”Tab 点击“开始评估”。"
                };
                ui.label(egui::RichText::new(empty_hint).size(11.0).weak());
            }

            // ---- 综合评估 ----
            egui::CollapsingHeader::new("综合评估").default_open(true).show(ui, |ui| {
                if self.ai.results.is_empty() {
                    ui.label(egui::RichText::new("未评估：尚无已完成的 AI 任务。").size(11.0).weak());
                } else {
                    let faces: usize = self.ai.results.iter().map(|r| r.face_count).sum();
                    ui.label(format!(
                        "已完成任务：{} 个几何 / {} 个面（{}，耗时 {} ms）",
                        self.ai.results.len(),
                        faces,
                        self.ai.mode.label(),
                        self.ai.last_elapsed_ms
                    ));
                    ui.label("制造工艺候选（面级概率均值派生汇总）：");
                    for result in &self.ai.results {
                        match &result.part {
                            Some(part) => {
                                ui.label(format!(
                                    "  几何 {}：{}（{:.1}%）",
                                    result.geometry_id.0,
                                    part.label_zh,
                                    part.probability * 100.0
                                ));
                            }
                            None => {
                                ui.label(format!("  几何 {}：无零件级汇总", result.geometry_id.0));
                            }
                        }
                    }
                }
                let errors: usize = self.dfm.results.iter().map(|r| r.error_count()).sum();
                let warnings: usize = self.dfm.results.iter().map(|r| r.warning_count()).sum();
                if self.dfm.results.is_empty() {
                    ui.label("制造风险汇总：尚未执行 DFM 确定性分析（不具备交叉验证条件）。");
                } else {
                    ui.label(format!(
                        "制造风险汇总（DFM）：{} 个几何 / 错误 {} / 警告 {}（AI 不覆盖确定性结果）",
                        self.dfm.results.len(),
                        errors,
                        warnings
                    ));
                }
                let statuses = self.ai_model_statuses();
                let not_ready: Vec<String> = statuses.iter()
                    .filter(|(_, status)| !status.is_runnable())
                    .map(|(id, status)| format!("{id}：{}", status.label_zh()))
                    .collect();
                if not_ready.is_empty() {
                    ui.label("未评估项目：无（全部注册模型已就绪）");
                } else {
                    ui.label(format!("未评估项目（{} 项，状态来自 ModelRegistry）：{}", not_ready.len(), not_ready.join("；")));
                }
                ui.label("模型适用条件：单实体精确 B-Rep；当前工艺需与所选模型适用范围一致；未校准概率不解释为制造成功率。");
                if self.ai.enable_performance {
                    ui.label("提示：性能预测开关已打开，但对应模型隔离，不会产生预测值。");
                }
            });

            if !self.ai.results.is_empty() {
                // ---- 制造工艺 ----
                egui::CollapsingHeader::new("制造工艺").default_open(true).show(ui, |ui| {
                    let mut class_counts = vec![0usize; PROCESS_CLASSES.len()];
                    for result in &self.ai.results {
                        for face in &result.faces {
                            if let Some(slot) = class_counts.get_mut(face.class_index) {
                                *slot += 1;
                            }
                        }
                    }
                    let total: usize = class_counts.iter().sum();
                    ui.label(format!("面级工艺分布（共 {} 面）：", total));
                    for (index, count) in class_counts.iter().enumerate() {
                        if *count == 0 {
                            continue;
                        }
                        let color = process_srgb(index);
                        ui.colored_label(
                            egui::Color32::from_rgb((color[0] * 255.0) as u8, (color[1] * 255.0) as u8, (color[2] * 255.0) as u8),
                            format!("  {}：{} 面（{:.1}%）", PROCESS_CLASSES[index].zh, count, *count as f32 / total.max(1) as f32 * 100.0),
                        );
                    }
                    if let Some((gid, face_id)) = self.ai.selected_face {
                        if let Some(result) = self.ai.results.iter().find(|r| r.geometry_id == gid) {
                            if let Some(face) = result.faces.iter().find(|f| f.face_id == face_id) {
                                ui.separator();
                                ui.label(format!("选中面 Face {}：{}（{:.1}%）", face.face_id, face.label_zh, face.probability * 100.0));
                                let features: Vec<String> = self
                                    .dfm
                                    .results
                                    .iter()
                                    .find(|r| r.geometry_id == result.geometry_id)
                                    .map(|r| {
                                        r.features
                                            .iter()
                                            .filter(|feature| feature.face_ids.iter().any(|id| id.0 == face_id))
                                            .map(|feature| format!("{}（{:?}）", feature.feature_id.0, feature.kind))
                                            .collect()
                                    })
                                    .unwrap_or_default();
                                if features.is_empty() {
                                    ui.label(egui::RichText::new("关联加工特征：无（尚未识别或该面未归属特征）").size(10.5).weak());
                                } else {
                                    ui.label(format!("关联加工特征：{}", features.join("，")));
                                }
                                egui::Grid::new(format!("ai_face_probs_{}", face.face_id)).num_columns(2).show(ui, |ui| {
                                    for (index, prob) in face.probs.iter().enumerate() {
                                        ui.label(format!("{}. {}", index + 1, PROCESS_CLASSES[index].zh));
                                        ui.label(format!("{:.3}", prob));
                                        ui.end_row();
                                    }
                                });
                            }
                        }
                    } else {
                        ui.label(egui::RichText::new("点击三维面、或在上方属性/结果窗口选择 Face 查看单面概率与关联加工特征。").size(10.5).weak());
                    }
                    if let Some(gid) = selected_geometry {
                        if let Some(result) = self.ai.results.iter().find(|r| r.geometry_id == gid) {
                            ui.separator();
                            ui.label(format!("结构树选中几何 {}：{} 个面已分类", gid.0, result.faces.len()));
                        }
                    }
                });

                // ---- 制造可行性 ----
                egui::CollapsingHeader::new("制造可行性").default_open(false).show(ui, |ui| {
                    let statuses = self.ai_model_statuses();
                    for (caption, id) in [
                        ("折弯可行性", "bendfm-feasibility"),
                        ("折弯碰撞风险", "bendfm-tool-collision"),
                        ("展开重叠风险", "bendfm-unfold-overlap"),
                    ] {
                        let state = statuses.iter().find(|(key, _)| key == id)
                            .map(|(_, status)| status.label_zh())
                            .unwrap_or("未注册");
                        ui.label(format!("{caption}：{state}（{id}）"));
                    }
                    let rows = self.ai_comparison_rows();
                    if rows.is_empty() {
                        ui.label("DFM 交叉验证结果：尚无对照结果");
                    } else {
                        ui.label("DFM 交叉验证结果：");
                        for row in &rows {
                            ui.label(format!("  几何 {}：{} — {}", row.geometry_id, row.status_label, row.detail));
                        }
                    }
                });

                // ---- 制造性能 ----
                egui::CollapsingHeader::new("制造性能").default_open(false).show(ui, |ui| {
                    let statuses = self.ai_model_statuses();
                    for (caption, id) in [
                        ("CNC 加工时间", "virl-cnc-time"),
                        ("增材制造时间", "virl-additive-time"),
                        ("残余应力预测", "virl-residual-stress"),
                        ("铺粉碰撞风险", "virl-recoat-collision"),
                    ] {
                        let state = statuses.iter().find(|(key, _)| key == id)
                            .map(|(_, status)| status.label_zh())
                            .unwrap_or("未注册");
                        ui.label(format!("{caption}：{state}（{id}）"));
                    }
                });

                // ---- 预测详情 ----
                egui::CollapsingHeader::new("预测详情").default_open(false).show(ui, |ui| {
                    egui::Grid::new("ai_prediction_detail").num_columns(2).show(ui, |ui| {
                        let descriptor = self.ai.runtime.as_ref().and_then(|rt| rt.model_descriptor("process-gnn").ok());
                        let availability = self.ai.runtime.as_ref().and_then(|rt| rt.availability("process-gnn").ok());
                        ui.label("模型名称"); ui.label(match descriptor { Some(d) => d.name.clone(), None => "未注册".into() }); ui.end_row();
                        ui.label("模型版本"); ui.label(match descriptor { Some(d) => d.version.clone(), None => "—".into() }); ui.end_row();
                        ui.label("权重版本"); ui.label(match availability {
                            Some(aag_rs::manufacturing::ModelAvailability::Available { sha1, size_bytes, .. }) => format!("SHA-1 {sha1}（{size_bytes} 字节）"),
                            _ => "未安装或校验未通过".into(),
                        }); ui.end_row();
                        ui.label("输入条件"); ui.label("10 维面属性 + 16 维边属性 + COO 面邻接，经 occt-topology 从 OCCT 精确实体提取"); ui.end_row();
                        ui.label("制造条件"); ui.label(self.ai.conditions_summary()); ui.end_row();
                        ui.label("预测单位"); ui.label("面级：9 类 softmax 概率（无量纲）；零件级：面级概率均值的派生汇总"); ui.end_row();
                        ui.label("预测概率"); ui.label("已给出类别概率，但未校准，因此不提供置信度（confidence 为空）"); ui.end_row();
                        ui.label("推理耗时"); ui.label(format!("{} ms（最近一次评估，含工艺图提取与渲染准备）", self.ai.last_elapsed_ms)); ui.end_row();
                        ui.label("适用范围"); ui.label("单实体精确 B-Rep 几何；非单实体几何会跳过并在结果窗口提示；不适合直接作为制造可行性结论"); ui.end_row();
                        ui.label("未评估原因"); ui.label({
                            let reasons: Vec<String> = self.ai_model_statuses()
                                .into_iter()
                                .filter(|(_, status)| !status.is_runnable())
                                .map(|(id, status)| format!("{id}：{}", status.label_zh()))
                                .collect();
                            if reasons.is_empty() { "无（当前注册表所有模型均具备运行条件）".into() } else { reasons.join("；") }
                        }); ui.end_row();
                    });
                    if !self.ai.notes.is_empty() {
                        ui.separator();
                        for note in &self.ai.notes {
                            ui.label(egui::RichText::new(format!("提示：{note}")).size(10.5).color(egui::Color32::from_rgb(224, 168, 88)));
                        }
                    }
                });
            }

            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("打开结果窗口").clicked() {
                    self.ai.show_window = true;
                }
                let overlay_label = if self.ai.color_overlay { "关闭面级工艺着色" } else { "面级工艺着色" };
                if ui.add_enabled(!self.ai.results.is_empty(), egui::Button::new(overlay_label)).clicked() {
                    let enabled = !self.ai.color_overlay;
                    self.ai_set_overlay(enabled);
                }
                if ui.add_enabled(!self.ai.results.is_empty(), egui::Button::new("清除高亮")).clicked() {
                    self.ai_clear_highlights();
                }
            });
        });
    }

    // ----- 评估设置窗口 ---------------------------------------------------------

    pub fn ai_settings_window(&mut self, ctx: &egui::Context) {
        if !self.ai.show_settings {
            return;
        }
        self.ai_refresh_model_state();
        let mut open = self.ai.show_settings;
        // 收集注册表模型状态，避免在闭包内同时借用 runtime 与可变字段。
        let mut models: Vec<(String, String, String, bool)> = Vec::new();
        if let Some(runtime) = self.ai.runtime.as_ref() {
            for descriptor in runtime.registry().list() {
                let status = runtime.registry().status(&descriptor.id, runtime.has_loader(&descriptor.id));
                models.push((
                    descriptor.id.clone(),
                    format!("{}（{}；适用工艺：{}）", descriptor.name, descriptor.source_license, descriptor.applicable_processes.join(", ")),
                    status.label_zh().to_string(),
                    status.is_runnable(),
                ));
            }
        }
        egui::Window::new("AI 评估设置")
            .open(&mut open)
            .default_size([560.0, 600.0])
            .resizable(true)
            .show(ctx, |ui| {
                ui.strong("分析模式（6.2）");
                for mode in AiMode::ALL {
                    ui.radio_value(&mut self.ai.mode, mode, format!("{} — {}", mode.label(), mode.description()));
                }
                ui.separator();
                ui.strong("分析范围");
                ui.horizontal(|ui| {
                    for scope in AiScope::ALL {
                        ui.radio_value(&mut self.ai.scope, scope, scope.label());
                    }
                });
                ui.label(
                    egui::RichText::new("“选中模型所在几何”仅评估结构树中当前选中的零件；未选中时会提示并中止。")
                        .size(10.5)
                        .weak(),
                );
                ui.separator();
                ui.strong("制造条件");
                ui.label(
                    egui::RichText::new("写入报告与模型上下文签名；制造方向、设备、材料或制造参数变化后重新评估会重新推理（缓存按条件签名失效）。")
                        .size(10.5)
                        .weak(),
                );
                egui::Grid::new("ai_condition_grid").num_columns(2).show(ui, |ui| {
                    ui.label("制造工艺"); ui.add(egui::TextEdit::singleline(&mut self.ai.process_condition).hint_text("如：CNC 加工 / 注塑 / 钣金 / 增材 / 熔模")); ui.end_row();
                    ui.label("制造方向"); ui.add(egui::TextEdit::singleline(&mut self.ai.direction).hint_text("如：Z 向 / 装夹方向")); ui.end_row();
                    ui.label("材料"); ui.add(egui::TextEdit::singleline(&mut self.ai.material).hint_text("如：45 钢 / ABS")); ui.end_row();
                    ui.label("设备"); ui.add(egui::TextEdit::singleline(&mut self.ai.equipment).hint_text("如：三轴立式加工中心")); ui.end_row();
                    ui.label("制造参数"); ui.add(egui::TextEdit::singleline(&mut self.ai.parameters).hint_text("如：刀具 Ø6、层厚 0.2 mm")); ui.end_row();
                });
                ui.separator();
                ui.strong("预测模型");
                for (id, name, state, available) in &models {
                    ui.horizontal(|ui| {
                        let selected = self.ai.selected_model == *id;
                        if selected {
                            ui.label(format!("● {id} — {name}"));
                        } else if *available && *id == "process-gnn" {
                            if ui.small_button(format!("选择 {id}")).clicked() {
                                self.ai.selected_model = id.clone();
                            }
                        } else {
                            ui.label(format!("○ {id}"));
                        }
                        ui.label(egui::RichText::new(state).size(10.5).weak());
                    });
                }
                let feasibility_ready = models.iter().any(|(id, _, _, ready)| *ready && id.starts_with("bendfm-"));
                let performance_ready = models.iter().any(|(id, _, _, ready)| *ready && id.starts_with("virl-"));
                ui.label(
                    egui::RichText::new("模型状态由 ModelRegistry 根据实际权重、推理加载器与验证记录动态计算；未就绪时不输出预测值。")
                        .size(10.5)
                        .weak(),
                );
                ui.separator();
                ui.strong("预测开关");
                ui.add_enabled(
                    feasibility_ready,
                    egui::Checkbox::new(&mut self.ai.enable_feasibility, "可行性预测（BenDFM / BenDFM-U）"),
                );
                ui.add_enabled(
                    performance_ready,
                    egui::Checkbox::new(&mut self.ai.enable_performance, "性能预测（VIRL 四项）"),
                );
                ui.checkbox(
                    &mut self.ai.enable_dfm_cross_check,
                    "DFM 交叉验证（AI 预测后按需调用 DFM-rs 确定性规则验证）",
                );
                ui.separator();
                ui.label(
                    egui::RichText::new(
                        "说明：未通过验证的模型不会默认启用；不适用当前工艺的功能保持禁用；所有不可用任务均不显示模拟或随机结果。",
                    )
                    .size(10.5)
                    .weak(),
                );
            });
        self.ai.show_settings = open;
    }

    // ----- 结果窗口 ------------------------------------------------------------

    pub fn ai_window(&mut self, ctx: &egui::Context) {
        if !self.ai.show_window {
            return;
        }
        let comparison = self.ai_comparison_rows();
        let history = self.ai.history.clone();
        let mut open = self.ai.show_window;
        let mut pressed: Option<(cad_ir::GeometryId, u64)> = None;
        let mut request_run = false;
        egui::Window::new("AI 评估预测")
            .open(&mut open)
            .default_size([820.0, 560.0])
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if ui.button("开始评估").clicked() {
                        request_run = true;
                    }
                    let color_label = if self.ai.color_overlay { "关闭工艺着色" } else { "面级工艺着色" };
                    if ui.add_enabled(!self.ai.results.is_empty(), egui::Button::new(color_label)).clicked() {
                        let enabled = !self.ai.color_overlay;
                        self.ai_set_overlay(enabled);
                    }
                    if ui.add_enabled(!self.ai.results.is_empty(), egui::Button::new("清除高亮")).clicked() {
                        self.ai_clear_highlights();
                    }
                    if ui.add_enabled(!self.ai.results.is_empty(), egui::Button::new("导出报告")).clicked() {
                        if let Some(path) = rfd::FileDialog::new()
                            .add_filter("AI 评估报告 (JSON)", &["json"])
                            .set_file_name("ai-report.json")
                            .save_file()
                        {
                            self.ai_export_report(&path);
                        }
                    }
                    let can_merge = !self.ai.results.is_empty() || !self.dfm.results.is_empty();
                    if ui.add_enabled(can_merge, egui::Button::new("导出综合报告")).clicked() {
                        if let Some(path) = rfd::FileDialog::new()
                            .add_filter("综合制造分析报告 (JSON)", &["json"])
                            .set_file_name("manufacturing-analysis.json")
                            .save_file()
                        {
                            self.ai_export_combined_report(&path);
                        }
                    }
                });
                ui.separator();
                ui.label(egui::RichText::new(&self.ai.status).size(11.5));
                let model_line = self.ai.runtime.as_ref()
                    .map(|runtime| runtime.registry().list().iter()
                        .map(|descriptor| {
                            let status = runtime.registry().status(&descriptor.id, runtime.has_loader(&descriptor.id));
                            format!("{} [{}]", descriptor.id, status.label_zh())
                        })
                        .collect::<Vec<_>>()
                        .join("；"))
                    .unwrap_or_else(|| "模型注册表未初始化".into());
                ui.label(egui::RichText::new(format!("模型状态（ModelRegistry）：{model_line}")).size(11.0).weak());
                ui.label(egui::RichText::new(format!("制造条件：{}", self.ai.conditions_summary())).size(11.0).weak());
                if !self.ai.notes.is_empty() {
                    for note in &self.ai.notes {
                        ui.label(egui::RichText::new(format!("提示：{note}")).size(11.0).color(egui::Color32::from_rgb(224, 168, 88)));
                    }
                }
                if !self.ai.report_status.is_empty() {
                    ui.label(egui::RichText::new(&self.ai.report_status).size(11.0).weak());
                }
                ui.separator();
                if self.ai.results.is_empty()
                    && matches!(self.ai.view_mode, AiViewMode::Summary | AiViewMode::Faces)
                {
                    ui.label("尚无结果：请先加载模型（“导入”路线，需 CAD-IR 精确 B-Rep），再点击“开始评估”。");
                    return;
                }
                ui.horizontal(|ui| {
                    if ui.selectable_label(self.ai.view_mode == AiViewMode::Summary, "零件级结果").clicked() {
                        self.ai.view_mode = AiViewMode::Summary;
                    }
                    if ui.selectable_label(self.ai.view_mode == AiViewMode::Faces, "面级结果").clicked() {
                        self.ai.view_mode = AiViewMode::Faces;
                    }
                    if ui.selectable_label(self.ai.view_mode == AiViewMode::Compare, "结果对比").clicked() {
                        self.ai.view_mode = AiViewMode::Compare;
                    }
                    if ui.selectable_label(self.ai.view_mode == AiViewMode::History, "历史记录").clicked() {
                        self.ai.view_mode = AiViewMode::History;
                    }
                });
                egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
                    if self.ai.view_mode == AiViewMode::Compare {
                        ui.strong("结果对比（AI 预测 vs DFM 确定性结果）");
                        ui.label(egui::RichText::new("AI 预测与 DFM 规则结果分别保留，AI 不覆盖确定性几何结论；状态基于同一制造命题的证据对照（证据支持/冲突/不可验证/不适用）。").size(11.0).weak());
                        if comparison.is_empty() {
                            ui.label("尚无 AI 或 DFM 评估结果，请先执行评估/分析。");
                        } else {
                            egui::Grid::new("ai_compare_grid").striped(true).num_columns(5).show(ui, |ui| {
                                ui.strong("几何"); ui.strong("状态"); ui.strong("AI 预测"); ui.strong("DFM 确定性结果"); ui.strong("说明"); ui.end_row();
                                for row in &comparison {
                                    ui.label(format!("{}", row.geometry_id));
                                    let color = match row.status_key {
                                        "evidence_supported" | "consistent" | "verified_pass" => {
                                            egui::Color32::from_rgb(120, 190, 120)
                                        }
                                        "evidence_conflict" | "verified_fail" | "conflict" => {
                                            egui::Color32::from_rgb(224, 120, 96)
                                        }
                                        "not_applicable" | "not_verifiable" | "not_evaluated" => {
                                            egui::Color32::from_rgb(190, 170, 110)
                                        }
                                        _ => egui::Color32::from_rgb(150, 170, 210),
                                    };
                                    ui.colored_label(color, row.status_label);
                                    ui.label(&row.ai_text);
                                    ui.label(&row.dfm_text);
                                    ui.label(&row.detail);
                                    ui.end_row();
                                }
                            });
                        }
                    } else if self.ai.view_mode == AiViewMode::History {
                        ui.strong("历次评估快照（不同制造条件 / 模型版本对比）");
                        if history.is_empty() {
                            ui.label("尚无评估快照。");
                        } else {
                            for snapshot in &history {
                                let parts = if snapshot.parts.is_empty() {
                                    "无零件级汇总".to_string()
                                } else {
                                    snapshot
                                        .parts
                                        .iter()
                                        .map(|(gid, label, prob)| format!("几何 {gid}：{label}（{:.1}%）", prob * 100.0))
                                        .collect::<Vec<_>>()
                                        .join("；")
                                };
                                ui.label(format!(
                                    "#{} [{}] {} ms｜权重 {}｜{}",
                                    snapshot.sequence,
                                    snapshot.mode.label(),
                                    snapshot.elapsed_ms,
                                    &snapshot.weights_version[..12.min(snapshot.weights_version.len())],
                                    snapshot.conditions
                                ));
                                ui.label(format!("    {} 个几何 / {} 个面｜{}", snapshot.geometry_count, snapshot.face_count, parts));
                            }
                            ui.label(egui::RichText::new("不同制造条件下的预测值仅作并列展示，不做无条件排名。").size(10.5).weak());
                        }
                    } else {
                        for result in &self.ai.results {
                            ui.horizontal(|ui| {
                                ui.strong(format!("几何 {}（{} 个面，{} 个实例）", result.geometry_id.0, result.face_count, result.model_indices.len()));
                            });
                            if let Some(part) = &result.part {
                                ui.label(format!(
                                    "推荐工艺：{}（均值概率 {:.1}%，derived={}）",
                                    part.label_zh,
                                    part.probability * 100.0,
                                    part.derived
                                ));
                                ui.horizontal_wrapped(|ui| {
                                    for (index, prob) in part.probs.iter().enumerate() {
                                        let color = process_srgb(index);
                                        ui.colored_label(
                                            egui::Color32::from_rgb((color[0] * 255.0) as u8, (color[1] * 255.0) as u8, (color[2] * 255.0) as u8),
                                            format!("{} {:.1}%", PROCESS_CLASSES[index].zh, prob * 100.0),
                                        );
                                    }
                                });
                            }
                            if self.ai.view_mode == AiViewMode::Faces {
                                egui::ScrollArea::vertical().max_height(260.0).id_salt(format!("ai_faces_{}", result.geometry_id.0)).show(ui, |ui| {
                                    egui::Grid::new(format!("ai_face_grid_{}", result.geometry_id.0)).striped(true).num_columns(4).show(ui, |ui| {
                                        ui.strong("Face ID"); ui.strong("工艺类别"); ui.strong("概率"); ui.strong("Top-3"); ui.end_row();
                                        for face in &result.faces {
                                            let selected = self.ai.selected_face == Some((result.geometry_id, face.face_id));
                                            if ui.selectable_label(selected, format!("{}", face.face_id)).clicked() {
                                                pressed = Some((result.geometry_id, face.face_id));
                                            }
                                            ui.label(&face.label_zh);
                                            ui.label(format!("{:.1}%", face.probability * 100.0));
                                            let mut order: Vec<usize> = (0..face.probs.len()).collect();
                                            order.sort_by(|&a, &b| face.probs[b].total_cmp(&face.probs[a]));
                                            let top = order.iter().take(3)
                                                .map(|&i| format!("{} {:.0}%", PROCESS_CLASSES[i].zh, face.probs[i] * 100.0))
                                                .collect::<Vec<_>>().join(" / ");
                                            ui.label(top);
                                            ui.end_row();
                                        }
                                    });
                                });
                            }
                            ui.separator();
                        }
                    }
                });
            });
        if let Some((gid, face_id)) = pressed {
            self.ai_pick(gid, face_id);
        }
        self.ai.show_window = open;
        if request_run {
            self.ai_run_evaluation();
        }
    }
}

/// Evidence-based comparison of one AI task against matching DFM evidence.
///
/// This never treats "DFM found no errors" as proof that an AI prediction is
/// correct. It compares the same manufacturing proposition: a predicted
/// drilling / turning / milling step against recognised hole / rotational /
/// pocket-slot features with the same geometry identity and process scope.
pub fn evidence_comparison(
    ai_classes: &[&str],
    dfm_features: &[dfm_rs::input::FeatureKind],
    dfm_process: dfm_rs::ManufacturingProcess,
    cross_enabled: bool,
    feature_recognition_skipped: bool,
) -> (&'static str, &'static str, String) {
    use dfm_rs::input::FeatureKind;
    if !cross_enabled {
        return (
            "ai_prediction",
            "AI预测",
            "未启用 DFM 交叉验证：仅保留 AI 预测，不做确定性验证".into(),
        );
    }
    if dfm_process != dfm_rs::ManufacturingProcess::CncMachining {
        return (
            "not_applicable",
            "工艺范围不适用",
            "当前 DFM 工艺非 CNC 机加工；面级机加工工步预测与该工艺命题不一致，不对 DFM 错误/警告做真伪判定".into(),
        );
    }
    if feature_recognition_skipped {
        return (
            "not_verifiable",
            "不具备验证条件",
            "DFM 加工特征识别被跳过或失败（非解析曲线/拓扑不完整），无法提供钻孔、车削、铣削证据".into(),
        );
    }
    if ai_classes.is_empty() {
        return ("not_evaluated", "未评估", "AI 未产生面级预测".into());
    }
    let count = |prefixes: &[&str]| -> usize {
        ai_classes
            .iter()
            .filter(|class| prefixes.iter().any(|prefix| class.starts_with(prefix)))
            .count()
    };
    let drilling = count(&["drilling"]);
    let turning = count(&["rough_turning", "finish_turning", "turning"]);
    let milling = count(&["rough_milling", "finish_milling", "milling"]);
    let holes = dfm_features.iter().filter(|kind| **kind == FeatureKind::Hole).count();
    let rotational = dfm_features.iter().filter(|kind| **kind == FeatureKind::Boss).count();
    let removal = dfm_features
        .iter()
        .filter(|kind| matches!(kind, FeatureKind::Pocket | FeatureKind::Slot | FeatureKind::Groove))
        .count();

    if drilling >= turning && drilling >= milling {
        if holes > 0 {
            (
                "evidence_supported",
                "证据支持",
                format!("AI 主要预测钻孔类工步（{drilling} 面）；DFM 识别到 {holes} 个孔特征，可作为孔工步几何证据（非完整工序验证）"),
            )
        } else {
            (
                "evidence_conflict",
                "证据冲突",
                format!("AI 主要预测钻孔类工步（{drilling} 面），但 DFM 未识别到孔特征；DFM 错误数不作为预测真伪依据"),
            )
        }
    } else if turning >= milling {
        if rotational > 0 {
            (
                "evidence_supported",
                "证据支持",
                format!("AI 主要预测车削类工步（{turning} 面）；DFM 识别到 {rotational} 个回转类特征，可部分支持回转轴证据"),
            )
        } else {
            (
                "not_verifiable",
                "不具备验证条件",
                "DFM 当前无车削回转特征/轴线约束证据，不能验证或否定车削工步预测".into(),
            )
        }
    } else if removal > 0 {
        (
            "evidence_supported",
            "证据支持",
            format!("AI 主要预测铣削类工步（{milling} 面）；DFM 识别到 {removal} 个槽/型腔特征，可部分支持铣削可达性证据"),
        )
    } else {
        (
            "not_verifiable",
            "不具备验证条件",
            "DFM 未提供槽/型腔/可达性验证证据，不能验证或否定铣削工步预测".into(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dfm_rs::input::FeatureKind;

    #[test]
    fn dfm_no_errors_does_not_verify_ai_prediction() {
        let ai_classes = vec!["drilling", "drilling_reaming", "drilling"];
        let (key, _, detail) = evidence_comparison(
            &ai_classes,
            &[],
            dfm_rs::ManufacturingProcess::CncMachining,
            true,
            false,
        );
        assert_eq!(key, "evidence_conflict");
        assert!(detail.contains("DFM 错误数不作为预测真伪依据"));
    }

    #[test]
    fn recognised_holes_support_drilling_evidence() {
        let ai_classes = vec!["drilling", "rough_milling"];
        let (key, _, _) = evidence_comparison(
            &ai_classes,
            &[FeatureKind::Hole],
            dfm_rs::ManufacturingProcess::CncMachining,
            true,
            false,
        );
        assert_eq!(key, "evidence_supported");
    }

    #[test]
    fn non_cnc_process_is_not_applicable() {
        let (key, _, _) = evidence_comparison(
            &["drilling"],
            &[FeatureKind::Hole],
            dfm_rs::ManufacturingProcess::SheetMetal,
            true,
            false,
        );
        assert_eq!(key, "not_applicable");
    }

    #[test]
    fn skipped_feature_recognition_is_not_verifiable() {
        let (key, _, _) = evidence_comparison(
            &["drilling"],
            &[],
            dfm_rs::ManufacturingProcess::CncMachining,
            true,
            true,
        );
        assert_eq!(key, "not_verifiable");
    }

    #[test]
    fn four_modes_keep_distinct_contracts() {
        assert_eq!(AiMode::ALL.len(), 4);
        assert!(AiMode::PureAi.description().contains("不运行 DFM"));
        assert!(AiMode::Parallel.description().contains("分别运行 DFM 与 AI"));
        assert!(AiMode::CrossValidate.description().contains("调用确定性规则验证"));
        assert!(AiMode::Reuse.description().contains("制造条件变化时 AI 重新评估"));
    }

    #[test]
    fn input_signature_tracks_geometry_version() {
        let mut bundle = crate::exact_geometry::ExactGeometryBundle::default();
        let first = AiState::input_signature(&bundle);
        bundle.entries.insert(
            cad_ir::GeometryId(1),
            crate::exact_geometry::ExactGeometryEntry {
                geometry_id: cad_ir::GeometryId(1),
                source: crate::exact_geometry::ExactGeometrySource::CadIrBrepPayload,
                capabilities: Default::default(),
                solids: Vec::new(),
                occt_face_ids: HashMap::new(),
                occt_edge_ids: HashMap::new(),
                unit_scale_to_mm: None,
                geometry_quality: "exact_solid".into(),
            },
        );
        let second = AiState::input_signature(&bundle);
        assert_ne!(first, second, "geometry version change must invalidate result reuse");
    }

    #[test]
    fn background_cancel_token_is_propagated() {
        let task = AiBackgroundTask {
            mode: AiMode::Parallel,
            cancel: Arc::new(AtomicBool::new(false)),
            receiver: None,
            started: std::time::Instant::now(),
        };
        assert!(!task.cancel.load(std::sync::atomic::Ordering::SeqCst));
        task.cancel();
        assert!(task.cancel.load(std::sync::atomic::Ordering::SeqCst));
    }
}
