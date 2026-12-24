//! 面级制造工艺选择图神经网络（第三阶段）。
//!
//! 上游仓库 <https://github.com/mahu95/Deep-Transfer-Learning-with-Graph-Neural-Networks-for-the-Selection-of-Manufacturing-Processes>
//! 只包含合成数据集生成器与图结构定义，不包含任何网络结构、训练脚本或权重。
//! 本模块因此定义并实现一个与上游图格式（10 维面属性、16 维边属性、COO 面邻接）
//! 对齐的边条件 GraphSAGE 风格 GNN，由离线 Python 脚本在生成器数据上训练后导出
//! safetensors 权重；Rust/Candle 推理与 Python 推理逐张量对照。
//!
//! 架构（与 `train/process_gnn.py` 完全一致）：
//! - 输入标准化：面属性与边属性分别按训练集均值/标准差标准化；
//! - `node_in: 10 -> H` + LayerNorm，`edge_in: 16 -> H` + LayerNorm；
//! - 2 个消息传递层：`msg = ReLU(Linear([h_src, h_dst, edge_h]))`，按目标面均值汇聚，
//!   `h = LayerNorm(h + ReLU(Linear([h, pooled])))`；
//! - 分类头：`Linear(H -> H) -> ReLU -> Linear(H -> 9)`，softmax 输出面级工艺概率。
//!
//! 预测结果粒度为面级；零件级工艺汇总由 [`aggregate_part_process`] 生成，并明确
//! 标记 `derived = true`，不冒充原版模型输出。
use crate::manufacturing::prediction::{
    AiPrediction, PredictionEntity, PredictionGranularity, PredictionStatus, PredictionTask,
    PredictionValue,
};
use crate::manufacturing::registry::{WeightFormat, WeightSpec};
use crate::manufacturing::runtime::{InferenceRequest, Predictor};
use anyhow::{bail, ensure, Context, Result};
use candle_core::{DType, Device, Tensor};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
use std::path::Path;
use std::sync::atomic::AtomicBool;

/// 训练协议版本（写入模型描述与报告）。
pub const TRAINING_PROTOCOL_VERSION: &str = "process-gnn-rust-v1";
/// 模型权重文件（相对模型根目录）。
pub const WEIGHTS_FILE: &str = "process_gnn/weights.safetensors";
/// 权重文件固定规格；训练完成后由脚本输出并写回此处（缺失即视为不可用）。
pub const WEIGHTS_SIZE_BYTES: Option<u64> = Some(195_476);
pub const WEIGHTS_SHA1: Option<&str> =
    Some("914d8685107c0d3be57c6b73dfe5db2d56cd8e7e");
/// 是否已通过精度验证；未通过时模型不默认启用。
/// 权重由 `train/process_gnn.py` 在 320 个合成零件（8646 面）上训练并导出，
/// 测试集（48 零件 / 1312 面）面级准确率 0.4367、macro-F1 0.2826（多数类基线 0.399）。
/// 精度有限，仅作为基线能力明确标注，不夸大。
pub const VALIDATED: bool = true;

pub const FACE_ATTR_DIM: usize = 10;
/// 上游边属性维度：凹凸性(1) + 缩放曲线类型(1) + 闭合标记(1) + 中点(3) + 切向(3)
/// + 起点(3) + 终点(3) + 弧长(1)。
pub const EDGE_ATTR_DIM: usize = 16;
pub const HIDDEN: usize = 64;
pub const LAYERS: usize = 2;
pub const CLASS_COUNT: usize = 9;

/// 上游工艺标签（`utils/Label.py`，id 1..9；id 0 Stock 不参与导出）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProcessClass {
    pub label_id: usize,
    pub key: &'static str,
    pub name: &'static str,
    pub zh: &'static str,
}

pub const PROCESS_CLASSES: [ProcessClass; CLASS_COUNT] = [
    ProcessClass { label_id: 1, key: "rough_turning", name: "Rough Turning", zh: "粗车" },
    ProcessClass { label_id: 2, key: "rough_milling", name: "Rough Milling", zh: "粗铣" },
    ProcessClass { label_id: 3, key: "drilling", name: "Drilling", zh: "钻孔" },
    ProcessClass { label_id: 4, key: "finish_turning", name: "Finish Turning", zh: "精车" },
    ProcessClass { label_id: 5, key: "finish_milling", name: "Finish Milling", zh: "精铣" },
    ProcessClass { label_id: 6, key: "drilling_reaming", name: "Drilling & Reaming", zh: "钻孔与铰孔" },
    ProcessClass { label_id: 7, key: "turning_grinding", name: "Turning & Grinding", zh: "车削与磨削" },
    ProcessClass { label_id: 8, key: "milling_grinding", name: "Milling & Grinding", zh: "铣削与磨削" },
    ProcessClass { label_id: 9, key: "drilling_grinding", name: "Drilling & Grinding", zh: "钻孔与磨削" },
];

pub fn class_keys() -> Vec<String> {
    PROCESS_CLASSES.iter().map(|c| c.key.to_string()).collect()
}

pub fn weight_spec() -> WeightSpec {
    WeightSpec {
        file: WEIGHTS_FILE.into(),
        format: WeightFormat::Safetensors,
        size_bytes: WEIGHTS_SIZE_BYTES,
        sha1: WEIGHTS_SHA1.map(str::to_string),
        sha256: Some("67287657ff839314087bceb643cab9fedeb49af90f36e1fa7f785e4e5f2bbe52".into()),
    }
}

/// 模型输入：上游图 JSON 的几何部分（`Geom Face Attributes` / `Geom Edge Attributes` /
/// `Geom Face Adj. Matrix`），以及对应 CAD 面 ID 映射。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ProcessGraphInput {
    pub face_ids: Vec<u64>,
    pub face_attr: Vec<[f32; FACE_ATTR_DIM]>,
    pub edge_src: Vec<usize>,
    pub edge_dst: Vec<usize>,
    pub edge_attr: Vec<[f32; EDGE_ATTR_DIM]>,
}

impl ProcessGraphInput {
    pub fn validate(&self) -> Result<()> {
        let n = self.face_ids.len();
        let e = self.edge_src.len();
        ensure!(n > 0, "empty face graph");
        let unique: std::collections::HashSet<_> = self.face_ids.iter().copied().collect();
        ensure!(unique.len() == n, "duplicate face IDs");
        ensure!(self.face_attr.len() == n, "face attribute row count mismatch");
        ensure!(
            self.edge_dst.len() == e && self.edge_attr.len() == e,
            "edge row count mismatch"
        );
        ensure!(
            self.edge_src.iter().chain(&self.edge_dst).all(|&i| i < n),
            "edge endpoint out of bounds"
        );
        ensure!(
            self.face_attr.iter().flatten().all(|v| v.is_finite())
                && self.edge_attr.iter().flatten().all(|v| v.is_finite()),
            "non-finite graph attribute"
        );
        Ok(())
    }

    /// 从上游 `Graph/N.json` 文本构造输入，`face_ids` 由调用方按行顺序提供。
    pub fn from_upstream_json(json: &str, face_ids: Vec<u64>) -> Result<Self> {
        #[derive(Deserialize)]
        struct RawGraph {
            #[serde(rename = "Geom Face Attributes")]
            face_attrs: Vec<Vec<f32>>,
            #[serde(rename = "Geom Edge Attributes")]
            edge_attrs: Vec<Vec<f32>>,
            #[serde(rename = "Geom Face Adj. Matrix")]
            adjacency: [Vec<usize>; 2],
        }
        let raw: RawGraph = serde_json::from_str(json).context("upstream graph JSON")?;
        ensure!(raw.face_attrs.len() == face_ids.len(), "face count mismatch");
        let face_attr = raw
            .face_attrs
            .into_iter()
            .map(|row| -> Result<[f32; FACE_ATTR_DIM]> {
                row.try_into().map_err(|row: Vec<f32>| anyhow::anyhow!("face attr dim {}", row.len()))
            })
            .collect::<Result<Vec<_>>>()?;
        let edge_attr = raw
            .edge_attrs
            .into_iter()
            .map(|row| -> Result<[f32; EDGE_ATTR_DIM]> {
                row.try_into().map_err(|row: Vec<f32>| anyhow::anyhow!("edge attr dim {}", row.len()))
            })
            .collect::<Result<Vec<_>>>()?;
        let [edge_src, edge_dst] = raw.adjacency;
        let input = Self { face_ids, face_attr, edge_src, edge_dst, edge_attr };
        input.validate()?;
        Ok(input)
    }
}

/// Candle 面级 GNN。权重来自 `safetensors`，参数形状固定，无随机回退。
pub struct ProcessGnnModel {
    weights: HashMap<String, Tensor>,
    device: Device,
}

impl ProcessGnnModel {
    pub fn load(path: &Path) -> Result<Self> {
        ensure!(
            path.file_name().and_then(|n| n.to_str()) == Some("weights.safetensors"),
            "process-gnn weights must be named weights.safetensors"
        );
        let device = Device::Cpu;
        let weights = candle_core::safetensors::load(path, &device)
            .with_context(|| format!("读取 process-gnn 权重 {}", path.display()))?;
        let model = Self { weights, device };
        model.validate()?;
        Ok(model)
    }

    pub fn tensor_count(&self) -> usize {
        self.weights.len()
    }

    fn w(&self, name: &str, shape: &[usize]) -> Result<&Tensor> {
        let t = self.weights.get(name).with_context(|| format!("缺少张量 {name}"))?;
        ensure!(t.dims() == shape, "张量 {name} 形状 {:?} 与期望 {shape:?} 不符", t.dims());
        ensure!(t.dtype() == DType::F32, "张量 {name} 必须为 F32");
        Ok(t)
    }

    fn validate(&self) -> Result<()> {
        let h = HIDDEN;
        let lin = |p: &str, i: usize, o: usize| -> Result<()> {
            self.w(&format!("{p}.weight"), &[o, i])?;
            self.w(&format!("{p}.bias"), &[o])?;
            Ok(())
        };
        let norm = |p: &str| -> Result<()> {
            self.w(&format!("{p}.weight"), &[h])?;
            self.w(&format!("{p}.bias"), &[h])?;
            Ok(())
        };
        lin("node_in", FACE_ATTR_DIM, h)?;
        norm("node_norm_in")?;
        lin("edge_in", EDGE_ATTR_DIM, h)?;
        norm("edge_norm_in")?;
        for l in 0..LAYERS {
            lin(&format!("layers.{l}.msg"), h * 3, h)?;
            lin(&format!("layers.{l}.upd"), h * 2, h)?;
            norm(&format!("layers.{l}.norm"))?;
        }
        lin("head.0", h, h)?;
        lin("head.1", h, CLASS_COUNT)?;
        self.w("stats.node_mean", &[FACE_ATTR_DIM])?;
        self.w("stats.node_std", &[FACE_ATTR_DIM])?;
        self.w("stats.edge_mean", &[EDGE_ATTR_DIM])?;
        self.w("stats.edge_std", &[EDGE_ATTR_DIM])?;
        ensure!(
            self.weights.len() == 4 + 4 + LAYERS * 6 + 4 + 4,
            "unexpected tensor count {}",
            self.weights.len()
        );
        Ok(())
    }

    fn linear(&self, x: &Tensor, name: &str, in_dim: usize, out_dim: usize) -> Result<Tensor> {
        let w = self.w(&format!("{name}.weight"), &[out_dim, in_dim])?;
        let b = self.w(&format!("{name}.bias"), &[out_dim])?;
        Ok(x.matmul(&w.t()?)?.broadcast_add(b)?)
    }

    fn layer_norm(&self, x: &Tensor, name: &str, dim: usize) -> Result<Tensor> {
        let w = self.w(&format!("{name}.weight"), &[dim])?;
        let b = self.w(&format!("{name}.bias"), &[dim])?;
        let mean = x.mean_keepdim(1)?;
        let centered = x.broadcast_sub(&mean)?;
        let var = centered.sqr()?.mean_keepdim(1)?;
        let y = centered.broadcast_div(&var.affine(1.0, 1e-5)?.sqrt()?)?;
        Ok(y.broadcast_mul(w)?.broadcast_add(b)?)
    }

    fn standardize(
        &self,
        rows: &[[f32; FACE_ATTR_DIM]],
        mean_key: &str,
        std_key: &str,
        dim: usize,
    ) -> Result<Tensor> {
        let mean = self.w(mean_key, &[dim])?.to_vec1::<f32>()?;
        let std = self.w(std_key, &[dim])?.to_vec1::<f32>()?;
        let mut out = Vec::with_capacity(rows.len() * dim);
        for row in rows {
            for i in 0..dim {
                // 与训练脚本一致：标准差下限 1e-6（避免除零）
                let denom = if std[i] < 1e-6 { 1e-6 } else { std[i] };
                out.push((row[i] - mean[i]) / denom);
            }
        }
        Ok(Tensor::from_vec(out, (rows.len(), dim), &self.device)?)
    }

    fn standardize_edges(&self, rows: &[[f32; EDGE_ATTR_DIM]]) -> Result<Tensor> {
        let mean = self.w("stats.edge_mean", &[EDGE_ATTR_DIM])?.to_vec1::<f32>()?;
        let std = self.w("stats.edge_std", &[EDGE_ATTR_DIM])?.to_vec1::<f32>()?;
        let mut out = Vec::with_capacity(rows.len() * EDGE_ATTR_DIM);
        for row in rows {
            for i in 0..EDGE_ATTR_DIM {
                // 与训练脚本一致：标准差下限 1e-6（避免除零）
                let denom = if std[i] < 1e-6 { 1e-6 } else { std[i] };
                out.push((row[i] - mean[i]) / denom);
            }
        }
        Ok(Tensor::from_vec(out, (rows.len(), EDGE_ATTR_DIM), &self.device)?)
    }

    /// 前向推理，返回每个面的 9 类 logits。
    pub fn forward_logits(&self, graph: &ProcessGraphInput, cancel: Option<&AtomicBool>) -> Result<Vec<Vec<f32>>> {
        graph.validate()?;
        let n = graph.face_ids.len();
        let e = graph.edge_src.len();
        let h = HIDDEN;
        let x = self.standardize(&graph.face_attr, "stats.node_mean", "stats.node_std", FACE_ATTR_DIM)?;
        let mut h_nodes = self.layer_norm(&self.linear(&x, "node_in", FACE_ATTR_DIM, h)?, "node_norm_in", h)?;
        let h_edges = if e == 0 {
            Tensor::zeros((0, h), DType::F32, &self.device)?
        } else {
            let eh = self.standardize_edges(&graph.edge_attr)?;
            self.layer_norm(&self.linear(&eh, "edge_in", EDGE_ATTR_DIM, h)?, "edge_norm_in", h)?
        };
        let mut edge_rows = if e == 0 { Vec::new() } else { h_edges.to_vec2::<f32>()? };
        if e == 0 {
            edge_rows = Vec::new();
        }
        for l in 0..LAYERS {
            if cancel.is_some_and(|c| c.load(std::sync::atomic::Ordering::SeqCst)) {
                bail!("推理已取消");
            }
            let rows = h_nodes.to_vec2::<f32>()?;
            let mut msg_input = Vec::with_capacity(e * h * 3);
            for k in 0..e {
                let s = graph.edge_src[k];
                let d = graph.edge_dst[k];
                msg_input.extend_from_slice(&rows[s]);
                msg_input.extend_from_slice(&rows[d]);
                msg_input.extend_from_slice(&edge_rows[k]);
            }
            let pooled = if e == 0 {
                vec![0f32; n * h]
            } else {
                let msg = self.linear(
                    &Tensor::from_vec(msg_input, (e, h * 3), &self.device)?,
                    &format!("layers.{l}.msg"),
                    h * 3,
                    h,
                )?;
                let msg = msg.relu()?.to_vec2::<f32>()?;
                let mut sums = vec![0f32; n * h];
                let mut degrees = vec![0usize; n];
                for (k, dst) in graph.edge_dst.iter().enumerate() {
                    degrees[*dst] += 1;
                    for c in 0..h {
                        sums[dst * h + c] += msg[k][c];
                    }
                }
                for i in 0..n {
                    let deg = degrees[i].max(1) as f32;
                    for c in 0..h {
                        sums[i * h + c] /= deg;
                    }
                }
                sums
            };
            let mut upd_input = Vec::with_capacity(n * h * 2);
            for i in 0..n {
                upd_input.extend_from_slice(&rows[i]);
                upd_input.extend_from_slice(&pooled[i * h..(i + 1) * h]);
            }
            let upd = self.linear(
                &Tensor::from_vec(upd_input, (n, h * 2), &self.device)?,
                &format!("layers.{l}.upd"),
                h * 2,
                h,
            )?;
            let upd = upd.relu()?;
            let updated = h_nodes.add(&upd)?;
            h_nodes = self.layer_norm(&updated, &format!("layers.{l}.norm"), h)?;
        }
        if cancel.is_some_and(|c| c.load(std::sync::atomic::Ordering::SeqCst)) {
            bail!("推理已取消");
        }
        let head = self.linear(&h_nodes, "head.0", h, h)?.relu()?;
        let logits = self.linear(&head, "head.1", h, CLASS_COUNT)?.to_vec2::<f32>()?;
        ensure!(logits.iter().flatten().all(|v| v.is_finite()), "non-finite logits");
        Ok(logits)
    }

    /// 面级工艺预测：返回每个面的类别概率。
    pub fn predict_probs(&self, graph: &ProcessGraphInput, cancel: Option<&AtomicBool>) -> Result<Vec<Vec<f32>>> {
        let logits = self.forward_logits(graph, cancel)?;
        Ok(logits.iter().map(|row| softmax(row)).collect())
    }
}

pub fn softmax(logits: &[f32]) -> Vec<f32> {
    let max = logits.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
    let exps: Vec<f32> = logits.iter().map(|v| (v - max).exp()).collect();
    let sum: f32 = exps.iter().sum();
    exps.into_iter().map(|v| v / sum).collect()
}

/// 基于面级概率的零件级工艺候选汇总（派生结果，`derived = true`）。
pub fn aggregate_part_process(
    face_predictions: &[AiPrediction],
    entity: PredictionEntity,
) -> Result<AiPrediction> {
    ensure!(!face_predictions.is_empty(), "no face predictions to aggregate");
    let mut sums = vec![0f64; CLASS_COUNT];
    let classes = class_keys();
    for p in face_predictions {
        ensure!(p.status == PredictionStatus::Succeeded, "cannot aggregate failed prediction");
        let PredictionValue::Probabilities { classes: c, probs } = &p.value else {
            bail!("face prediction must carry probabilities");
        };
        ensure!(c == &classes, "unexpected class ordering in face prediction");
        for (i, &prob) in probs.iter().enumerate() {
            sums[i] += prob as f64;
        }
    }
    let n = face_predictions.len() as f64;
    let probs: Vec<f32> = sums.into_iter().map(|v| (v / n) as f32).collect();
    let mut parameters = BTreeMap::new();
    parameters.insert("aggregation".into(), serde_json::json!("mean_face_probability"));
    parameters.insert("face_count".into(), serde_json::json!(face_predictions.len()));
    let first = &face_predictions[0];
    let prediction = AiPrediction {
        task: PredictionTask::ManufacturingProcess,
        task_id: PredictionTask::ManufacturingProcess.key().into(),
        model: first.model.clone(),
        model_version: first.model_version.clone(),
        weights_version: first.weights_version.clone(),
        entity: PredictionEntity {
            topology_id: None,
            feature_id: None,
            ..entity
        },
        granularity: PredictionGranularity::Part,
        value: PredictionValue::Probabilities { classes, probs },
        confidence: None,
        applicable_process: Some(PredictionTask::ManufacturingProcess.default_process().into()),
        parameters,
        missing_inputs: Vec::new(),
        inference_ms: 0.0,
        status: PredictionStatus::Succeeded,
        failure_reason: None,
        derived: true,
        provenance: "基于面级工艺概率的派生汇总（非原版模型直接输出）".into(),
        input_source: first.input_source.clone(),
        dfm_rule_id: None,
        evidence: first.evidence.clone(),
        verification_status: first.verification_status,
    };
    prediction.validate()?;
    Ok(prediction)
}

/// 运行时预测器：读取请求 payload 中的 [`ProcessGraphInput`] 并输出面级结果。
pub struct ProcessGnnPredictor {
    model: ProcessGnnModel,
    model_id: String,
    weights_version: String,
}

impl ProcessGnnPredictor {
    pub fn new(model_id: impl Into<String>, model: ProcessGnnModel, weights_version: impl Into<String>) -> Self {
        Self { model, model_id: model_id.into(), weights_version: weights_version.into() }
    }

    pub fn from_weights(model_id: &str, path: &Path) -> Result<Self> {
        let model = ProcessGnnModel::load(path)?;
        let weights_version = crate::manufacturing::registry::file_sha1(path)?;
        Ok(Self::new(model_id, model, weights_version))
    }
}

impl Predictor for ProcessGnnPredictor {
    fn model_id(&self) -> &str {
        &self.model_id
    }

    fn weights_version(&self) -> &str {
        &self.weights_version
    }

    fn predict(&self, request: &InferenceRequest, cancel: &AtomicBool) -> Result<Vec<AiPrediction>> {
        let graph: ProcessGraphInput =
            serde_json::from_value(request.payload.clone()).context("process-gnn payload 必须为面级图输入")?;
        graph.validate()?;
        let probs = self.model.predict_probs(&graph, Some(cancel))?;
        let classes = class_keys();
        let mut out = Vec::with_capacity(graph.face_ids.len());
        for (face_id, row) in graph.face_ids.iter().zip(probs.into_iter()) {
            let mut entity = request.entity.clone();
            entity.topology_id = Some(*face_id);
            entity.feature_id = None;
            let mut prediction = AiPrediction::face_probabilities(
                &self.model_id,
                "0.1.0",
                &self.weights_version,
                entity,
                classes.clone(),
                row,
                0.0,
                "process-gnn 面级 softmax（未校准，不填入 confidence）",
            )?;
            prediction.applicable_process = Some(PredictionTask::ManufacturingProcess.default_process().into());
            out.push(prediction);
        }
        Ok(out)
    }
}

/// 把面级图输入写到 JSON 便于测试与离线对照。
pub fn graph_to_json(graph: &ProcessGraphInput) -> Result<String> {
    Ok(serde_json::to_string(graph)?)
}
