//! 统一 AI 评估预测结果接口（第二阶段 2.4）。
//!
//! 所有制造 AI 模型（工艺选择 GNN、VIRL、BenDFM / BenDFM-U）都通过
//! [`AiPrediction`] 输出结果，避免各模型各自定义互不兼容的结果结构。
//!
//! 粒度契约：`Part` 结果不得携带面/特征/边 ID；`Face` 结果必须携带
//! `topology_id`；`Feature` 结果必须携带 `feature_id`；`Edge` 结果必须携带
//! `topology_id`（边 ID）。零件级汇总必须标记 `derived = true`，不允许把
//! 零件级预测伪装成面级预测。
use anyhow::{bail, ensure, Result};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// 预测任务类型。键名用于 JSON 序列化与模型注册表。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PredictionTask {
    /// 面级制造工艺分类（制造工艺选择 GNN）。
    ManufacturingProcess,
    /// 零件级 CNC 加工时间估计（VIRL）。
    CncMachiningTime,
    /// 零件级增材制造时间估计（VIRL）。
    AdditivePrintTime,
    /// 零件级残余应力标量预测（VIRL）。
    ResidualStress,
    /// 零件级粉床铺粉刮刀干涉风险（VIRL recoat）。
    PowderRecoatCollision,
    /// 零件级钣金折弯可行性（BenDFM）。
    BendFeasibility,
    /// 零件级钣金折弯工艺碰撞风险（BenDFM `y_tool_collision`）。
    BendCollision,
    /// 零件级钣金展开重叠风险（BenDFM-U `y_unfolding_collision`）。
    UnfoldOverlap,
}

impl PredictionTask {
    pub const ALL: [PredictionTask; 8] = [
        PredictionTask::ManufacturingProcess,
        PredictionTask::CncMachiningTime,
        PredictionTask::AdditivePrintTime,
        PredictionTask::ResidualStress,
        PredictionTask::PowderRecoatCollision,
        PredictionTask::BendFeasibility,
        PredictionTask::BendCollision,
        PredictionTask::UnfoldOverlap,
    ];

    pub fn key(self) -> &'static str {
        match self {
            Self::ManufacturingProcess => "manufacturing_process",
            Self::CncMachiningTime => "cnc_machining_time",
            Self::AdditivePrintTime => "additive_print_time",
            Self::ResidualStress => "residual_stress",
            Self::PowderRecoatCollision => "powder_recoat_collision",
            Self::BendFeasibility => "bend_feasibility",
            Self::BendCollision => "bend_collision",
            Self::UnfoldOverlap => "unfold_overlap",
        }
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::ManufacturingProcess => "面级制造工艺",
            Self::CncMachiningTime => "CNC 加工时间",
            Self::AdditivePrintTime => "增材制造时间",
            Self::ResidualStress => "残余应力",
            Self::PowderRecoatCollision => "铺粉碰撞风险",
            Self::BendFeasibility => "折弯可行性",
            Self::BendCollision => "折弯碰撞风险",
            Self::UnfoldOverlap => "展开重叠风险",
        }
    }

    /// 该任务的结果粒度。面级任务与零件级任务在此固定声明，防止运行时错配。
    pub fn granularity(self) -> PredictionGranularity {
        match self {
            Self::ManufacturingProcess => PredictionGranularity::Face,
            _ => PredictionGranularity::Part,
        }
    }

    /// 默认适用制造工艺标识。
    pub fn default_process(self) -> &'static str {
        match self {
            Self::ManufacturingProcess => "multiple",
            Self::CncMachiningTime => "cnc_machining",
            Self::AdditivePrintTime | Self::ResidualStress | Self::PowderRecoatCollision => {
                "additive_manufacturing"
            }
            Self::BendFeasibility | Self::BendCollision | Self::UnfoldOverlap => "sheet_metal",
        }
    }
}

/// 预测结果粒度（第二阶段 2.4 明确区分）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PredictionGranularity {
    Part,
    Feature,
    Face,
    Edge,
    Region,
}

impl PredictionGranularity {
    pub fn label(self) -> &'static str {
        match self {
            Self::Part => "零件级",
            Self::Feature => "加工特征级",
            Self::Face => "面级",
            Self::Edge => "边级",
            Self::Region => "空间区域级",
        }
    }
}

/// 预测引用的实体标识。`definition_id` / `occurrence_id` 对应零件定义与装配实例。
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PredictionEntity {
    pub geometry_id: Option<u64>,
    pub definition_id: Option<String>,
    pub occurrence_id: Option<String>,
    pub feature_id: Option<String>,
    pub topology_id: Option<u64>,
}

impl PredictionEntity {
    pub fn for_geometry(geometry_id: u64) -> Self {
        Self { geometry_id: Some(geometry_id), ..Self::default() }
    }
    pub fn with_face(mut self, topology_id: u64) -> Self {
        self.topology_id = Some(topology_id);
        self
    }
    pub fn with_feature(mut self, feature_id: impl Into<String>) -> Self {
        self.feature_id = Some(feature_id.into());
        self
    }
    pub fn with_definition(mut self, definition_id: impl Into<String>) -> Self {
        self.definition_id = Some(definition_id.into());
        self
    }
    pub fn with_occurrence(mut self, occurrence_id: impl Into<String>) -> Self {
        self.occurrence_id = Some(occurrence_id.into());
        self
    }
}

/// 预测值：标量（带单位）、类别或类别概率分布。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PredictionValue {
    Scalar { value: f32, unit: String },
    Class { class_id: usize, label: String },
    Probabilities { classes: Vec<String>, probs: Vec<f32> },
    /// 未评估 / 失败结果：不得用 NaN、0 或固定概率冒充预测值。
    Unavailable,
}

impl PredictionValue {
    pub fn scalar(value: f32, unit: impl Into<String>) -> Self {
        Self::Scalar { value, unit: unit.into() }
    }
    pub fn class(class_id: usize, label: impl Into<String>) -> Self {
        Self::Class { class_id, label: label.into() }
    }
    pub fn probabilities(classes: Vec<String>, probs: Vec<f32>) -> Self {
        Self::Probabilities { classes, probs }
    }
    pub fn unit(&self) -> Option<&str> {
        match self {
            Self::Scalar { unit, .. } => Some(unit),
            _ => None,
        }
    }
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Unavailable => {}
            Self::Scalar { value, unit } => {
                ensure!(value.is_finite(), "non-finite scalar prediction");
                ensure!(!unit.trim().is_empty(), "scalar prediction requires a unit");
            }
            Self::Class { label, .. } => ensure!(!label.trim().is_empty(), "class label required"),
            Self::Probabilities { classes, probs } => {
                ensure!(!classes.is_empty(), "empty class list");
                ensure!(classes.len() == probs.len(), "class/probability length mismatch");
                ensure!(classes.iter().all(|c| !c.trim().is_empty()), "empty class label");
                ensure!(probs.iter().all(|p| p.is_finite() && (0.0..=1.0).contains(p)), "probability out of range");
                let sum: f32 = probs.iter().sum();
                ensure!((sum - 1.0).abs() < 1e-3, "probabilities must sum to 1, got {sum}");
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PredictionStatus {
    Succeeded,
    Failed,
    InvalidInput,
    Cancelled,
    NotEvaluated,
}

/// 验证状态（TASK-43）：仅允许由真实 DFM 证据或真实输入/模型状态得出。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VerificationStatus {
    EvidenceSupported,
    EvidenceConflict,
    NotVerifiable,
    NotApplicable,
    MissingInput,
    ModelUnavailable,
    InferenceFailed,
    NotEvaluated,
}

impl Default for VerificationStatus {
    fn default() -> Self {
        Self::NotEvaluated
    }
}

impl VerificationStatus {
    pub fn key(self) -> &'static str {
        match self {
            Self::EvidenceSupported => "evidence_supported",
            Self::EvidenceConflict => "evidence_conflict",
            Self::NotVerifiable => "not_verifiable",
            Self::NotApplicable => "not_applicable",
            Self::MissingInput => "missing_input",
            Self::ModelUnavailable => "model_unavailable",
            Self::InferenceFailed => "inference_failed",
            Self::NotEvaluated => "not_evaluated",
        }
    }

    pub fn label_zh(self) -> &'static str {
        match self {
            Self::EvidenceSupported => "证据支持",
            Self::EvidenceConflict => "证据冲突",
            Self::NotVerifiable => "不具备验证条件",
            Self::NotApplicable => "工艺范围不适用",
            Self::MissingInput => "缺少输入",
            Self::ModelUnavailable => "模型不可用",
            Self::InferenceFailed => "推理失败",
            Self::NotEvaluated => "未评估",
        }
    }
}

/// 一条统一 AI 预测结果。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AiPrediction {
    pub task: PredictionTask,
    #[serde(default)]
    pub task_id: String,
    pub model: String,
    pub model_version: String,
    pub weights_version: String,
    pub entity: PredictionEntity,
    pub granularity: PredictionGranularity,
    pub value: PredictionValue,
    /// 经过验证的置信度；未做校准的 softmax 概率不得填入此字段。
    pub confidence: Option<f32>,
    /// 适用制造工艺标识。
    pub applicable_process: Option<String>,
    /// 推理时使用的制造参数（工艺配置、方向、材料等）。
    pub parameters: BTreeMap<String, serde_json::Value>,
    /// 缺失的输入条件（有效预测时为空）。
    pub missing_inputs: Vec<String>,
    pub inference_ms: f64,
    pub status: PredictionStatus,
    pub failure_reason: Option<String>,
    /// 是否为基于面级结果的派生汇总（仅允许零件级使用）。
    pub derived: bool,
    /// 结果来源说明，例如任务头名称或汇总方式。
    pub provenance: String,
    /// 精确几何输入来源（如 cad_ir_brep_payload / xde_fallback）。
    #[serde(default)]
    pub input_source: String,
    /// 关联的 DFM 确定性规则 ID（无对应证据时为空）。
    #[serde(default)]
    pub dfm_rule_id: Option<String>,
    /// 支撑或冲突的几何证据说明（不得伪造）。
    #[serde(default)]
    pub evidence: Vec<String>,
    /// 与 DFM 证据或输入/模型状态对照得到的验证状态。
    #[serde(default)]
    pub verification_status: VerificationStatus,
}

impl AiPrediction {
    /// 构造一条失败/不可用结果（模型缺权重、输入缺失、取消等）。
    pub fn failure(
        task: PredictionTask,
        model: impl Into<String>,
        model_version: impl Into<String>,
        weights_version: impl Into<String>,
        status: PredictionStatus,
        reason: impl Into<String>,
    ) -> Self {
        let verification_status = match status {
            PredictionStatus::Failed => VerificationStatus::InferenceFailed,
            PredictionStatus::InvalidInput => VerificationStatus::MissingInput,
            PredictionStatus::Cancelled | PredictionStatus::NotEvaluated => VerificationStatus::NotEvaluated,
            PredictionStatus::Succeeded => VerificationStatus::NotEvaluated,
        };
        Self {
            task,
            task_id: task.key().into(),
            model: model.into(),
            model_version: model_version.into(),
            weights_version: weights_version.into(),
            entity: PredictionEntity::default(),
            granularity: task.granularity(),
            value: PredictionValue::Unavailable,
            confidence: None,
            applicable_process: None,
            parameters: BTreeMap::new(),
            missing_inputs: Vec::new(),
            inference_ms: 0.0,
            status,
            failure_reason: Some(reason.into()),
            derived: false,
            provenance: String::new(),
            input_source: String::new(),
            dfm_rule_id: None,
            evidence: Vec::new(),
            verification_status,
        }
    }

    /// 输出统一预测结果记录（TASK-42 要求的 18 项字段）。
    /// 失败/未评估结果使用 null，不输出 NaN、0 或固定概率。
    pub fn unified_record(&self) -> serde_json::Value {
        let (prediction_value, unit, probability) = match &self.value {
            PredictionValue::Scalar { value, unit } => {
                (serde_json::json!(value), Some(unit.clone()), None)
            }
            PredictionValue::Class { class_id, label } => {
                (serde_json::json!({ "class_id": class_id, "label": label }), None, None)
            }
            PredictionValue::Probabilities { classes, probs } => {
                let best = self.argmax().map(|(_, p)| p);
                (
                    serde_json::json!({ "classes": classes, "probs": probs }),
                    None,
                    best,
                )
            }
            PredictionValue::Unavailable => (serde_json::Value::Null, None, None),
        };
        serde_json::json!({
            "TaskId": self.task_id,
            "ModelId": self.model,
            "ModelVersion": self.model_version,
            "WeightsVersion": self.weights_version,
            "GeometryId": self.entity.geometry_id,
            "OccurrenceId": self.entity.occurrence_id,
            "TopologyId": self.entity.topology_id,
            "FeatureId": self.entity.feature_id,
            "PredictionValue": prediction_value,
            "Unit": unit,
            "Probability": probability,
            "ManufacturingConditions": self.parameters,
            "InputSource": if self.input_source.is_empty() { serde_json::Value::Null } else { serde_json::json!(self.input_source) },
            "DfmRuleId": self.dfm_rule_id,
            "Evidence": self.evidence,
            "PredictionStatus": self.status,
            "VerificationStatus": self.verification_status,
            "ElapsedTime": self.inference_ms,
        })
    }

    /// 检查粒度与实体一致性、概率合法性、状态字段一致性。
    pub fn validate(&self) -> Result<()> {
        ensure!(!self.task_id.trim().is_empty(), "task id required");
        ensure!(!self.model.trim().is_empty(), "model id required");
        ensure!(!self.model_version.trim().is_empty(), "model version required");
        ensure!(!self.weights_version.trim().is_empty(), "weights version required");
        ensure!(self.inference_ms.is_finite() && self.inference_ms >= 0.0, "invalid inference time");
        if let Some(c) = self.confidence {
            ensure!(c.is_finite() && (0.0..=1.0).contains(&c), "confidence out of range");
        }
        if self.derived {
            ensure!(self.granularity == PredictionGranularity::Part, "only part-level results may be derived aggregates");
        }
        ensure!(
            !self.failure_reason.as_deref().map(str::trim).unwrap_or("").is_empty()
                || self.status == PredictionStatus::Succeeded
                || self.status == PredictionStatus::NotEvaluated,
            "failed/cancelled/invalid prediction requires a failure reason"
        );
        match self.status {
            PredictionStatus::Succeeded => {
                match self.granularity {
                    PredictionGranularity::Part => {
                        ensure!(self.entity.topology_id.is_none(), "part-level prediction must not carry topology_id");
                        ensure!(self.entity.feature_id.is_none(), "part-level prediction must not carry feature_id");
                    }
                    PredictionGranularity::Face | PredictionGranularity::Edge => {
                        ensure!(self.entity.topology_id.is_some(), "face/edge prediction requires topology_id");
                    }
                    PredictionGranularity::Feature => {
                        ensure!(self.entity.feature_id.is_some(), "feature prediction requires feature_id");
                    }
                    PredictionGranularity::Region => {
                        ensure!(
                            self.entity.topology_id.is_some() || self.entity.feature_id.is_some() || self.derived,
                            "region prediction requires a topology/feature reference or derived flag"
                        );
                    }
                }
                ensure!(self.missing_inputs.is_empty(), "successful prediction must not have missing inputs");
                ensure!(self.failure_reason.is_none(), "successful prediction must not carry a failure reason");
                ensure!(
                    self.value != PredictionValue::Unavailable,
                    "successful prediction must carry a real value"
                );
                ensure!(
                    self.verification_status != VerificationStatus::InferenceFailed
                        && self.verification_status != VerificationStatus::ModelUnavailable
                        && self.verification_status != VerificationStatus::MissingInput,
                    "successful prediction cannot carry a failure verification status"
                );
                self.value.validate()?;
                let expected = self.task.granularity();
                ensure!(
                    self.granularity == expected || self.derived,
                    "task {:?} requires granularity {}, got {}",
                    self.task,
                    expected.label(),
                    self.granularity.label()
                );
            }
            PredictionStatus::Failed
            | PredictionStatus::InvalidInput
            | PredictionStatus::Cancelled
            | PredictionStatus::NotEvaluated => {
                ensure!(
                    self.value == PredictionValue::Unavailable,
                    "unevaluated/failed prediction must not fabricate a numeric value"
                );
                ensure!(self.confidence.is_none(), "unevaluated/failed prediction must not carry confidence");
            }
        }
        Ok(())
    }

    /// 便捷构造：面级概率预测（成功）。
    #[allow(clippy::too_many_arguments)]
    pub fn face_probabilities(
        model: impl Into<String>,
        model_version: impl Into<String>,
        weights_version: impl Into<String>,
        entity: PredictionEntity,
        classes: Vec<String>,
        probs: Vec<f32>,
        inference_ms: f64,
        provenance: impl Into<String>,
    ) -> Result<Self> {
        let probs = softmax_if_needed(probs)?;
        let class_id = probs
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1).then_with(|| b.0.cmp(&a.0)))
            .map(|(i, _)| i)
            .unwrap_or(0);
        let prediction = Self {
            task: PredictionTask::ManufacturingProcess,
            task_id: PredictionTask::ManufacturingProcess.key().into(),
            model: model.into(),
            model_version: model_version.into(),
            weights_version: weights_version.into(),
            entity,
            granularity: PredictionGranularity::Face,
            value: PredictionValue::Probabilities { classes, probs },
            confidence: None,
            applicable_process: Some(PredictionTask::ManufacturingProcess.default_process().into()),
            parameters: BTreeMap::new(),
            missing_inputs: Vec::new(),
            inference_ms,
            status: PredictionStatus::Succeeded,
            failure_reason: None,
            derived: false,
            provenance: provenance.into(),
            input_source: String::new(),
            dfm_rule_id: None,
            evidence: Vec::new(),
            verification_status: VerificationStatus::NotEvaluated,
        };
        let _ = class_id;
        prediction.validate()?;
        Ok(prediction)
    }

    pub fn unit(&self) -> Option<&str> {
        self.value.unit()
    }

    pub fn argmax(&self) -> Option<(&str, f32)> {
        match &self.value {
            PredictionValue::Probabilities { classes, probs } => probs
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1).then_with(|| b.0.cmp(&a.0)))
                .map(|(i, &p)| (classes[i].as_str(), p)),
            PredictionValue::Class { label, .. } => Some((label.as_str(), 1.0)),
            PredictionValue::Scalar { .. } | PredictionValue::Unavailable => None,
        }
    }
}

fn softmax_if_needed(values: Vec<f32>) -> Result<Vec<f32>> {
    if values.is_empty() {
        bail!("empty probability vector");
    }
    ensure!(values.iter().all(|v| v.is_finite()), "non-finite probability");
    let sum: f32 = values.iter().sum();
    if sum > 0.0 && (sum - 1.0).abs() < 1e-3 {
        return Ok(values);
    }
    let max = values.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
    let exps: Vec<f32> = values.iter().map(|v| (v - max).exp()).collect();
    let total: f32 = exps.iter().sum();
    Ok(exps.into_iter().map(|v| v / total).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn probs() -> PredictionValue {
        PredictionValue::probabilities(vec!["a".into(), "b".into()], vec![0.7, 0.3])
    }

    #[test]
    fn face_prediction_requires_topology_id() {
        let mut p = AiPrediction::face_probabilities(
            "m",
            "1",
            "w1",
            PredictionEntity::for_geometry(7).with_face(1),
            vec!["a".into(), "b".into()],
            vec![0.7, 0.3],
            1.0,
            "test",
        )
        .unwrap();
        assert!(p.validate().is_ok());
        p.entity.topology_id = None;
        assert!(p.validate().is_err());
    }

    #[test]
    fn part_prediction_rejects_face_ids_and_unmarked_derivation() {
        let mut p = AiPrediction {
            task: PredictionTask::CncMachiningTime,
            task_id: PredictionTask::CncMachiningTime.key().into(),
            model: "virl".into(),
            model_version: "1".into(),
            weights_version: "w".into(),
            entity: PredictionEntity::for_geometry(1),
            granularity: PredictionGranularity::Part,
            value: PredictionValue::scalar(12.5, "min"),
            confidence: None,
            applicable_process: Some("cnc_machining".into()),
            parameters: BTreeMap::new(),
            missing_inputs: vec![],
            inference_ms: 0.5,
            status: PredictionStatus::Succeeded,
            failure_reason: None,
            derived: false,
            provenance: "head".into(),
            input_source: "cad_ir_brep_payload".into(),
            dfm_rule_id: None,
            evidence: vec![],
            verification_status: VerificationStatus::NotEvaluated,
        };
        assert!(p.validate().is_ok());
        p.entity.topology_id = Some(3);
        assert!(p.validate().is_err());
        p.entity.topology_id = None;
        p.derived = true;
        p.granularity = PredictionGranularity::Face;
        assert!(p.validate().is_err(), "derived flag only allowed for part-level");
    }

    #[test]
    fn probability_validation_and_softmax_normalization() {
        assert!(probs().validate().is_ok());
        assert!(PredictionValue::probabilities(vec!["a".into()], vec![1.4]).validate().is_err());
        assert!(PredictionValue::probabilities(vec!["a".into(), "b".into()], vec![0.2, 0.2]).validate().is_err());
        let p = AiPrediction::face_probabilities(
            "m",
            "1",
            "w1",
            PredictionEntity::for_geometry(1).with_face(2),
            vec!["a".into(), "b".into(), "c".into()],
            vec![1.0, 1.0, 1.0],
            0.2,
            "logits",
        )
        .unwrap();
        assert_eq!(p.argmax().unwrap().0, "a");
        match p.value {
            PredictionValue::Probabilities { probs, .. } => assert!((probs[0] - 1.0 / 3.0).abs() < 1e-5),
            _ => panic!(),
        }
    }

    #[test]
    fn successful_prediction_rejects_missing_inputs_and_missing_reason_on_failure() {
        let mut p = AiPrediction::face_probabilities(
            "m",
            "1",
            "w1",
            PredictionEntity::for_geometry(1).with_face(2),
            vec!["a".into()],
            vec![1.0],
            0.0,
            "x",
        )
        .unwrap();
        p.missing_inputs.push("step_file".into());
        assert!(p.validate().is_err());
        let f = AiPrediction::failure(
            PredictionTask::BendCollision,
            "bendfm",
            "0.1",
            "none",
            PredictionStatus::Failed,
            "weights missing",
        );
        assert!(f.validate().is_ok());
    }

    #[test]
    fn failure_never_fabricates_numeric_value_and_exposes_all_unified_fields() {
        let f = AiPrediction::failure(
            PredictionTask::BendCollision,
            "bendfm",
            "0.1",
            "none",
            PredictionStatus::Failed,
            "weights missing",
        );
        assert!(f.validate().is_ok());
        assert_eq!(f.value, PredictionValue::Unavailable);
        assert_eq!(f.verification_status, VerificationStatus::InferenceFailed);
        let record = f.unified_record();
        for key in [
            "TaskId", "ModelId", "ModelVersion", "WeightsVersion", "GeometryId",
            "OccurrenceId", "TopologyId", "FeatureId", "PredictionValue", "Unit",
            "Probability", "ManufacturingConditions", "InputSource", "DfmRuleId",
            "Evidence", "PredictionStatus", "VerificationStatus", "ElapsedTime",
        ] {
            assert!(record.get(key).is_some(), "missing unified field {key}");
        }
        assert!(record["PredictionValue"].is_null());
        assert!(record["Probability"].is_null());
        assert_eq!(record["VerificationStatus"], "inference_failed");
    }

    #[test]
    fn successful_prediction_rejects_unavailable_value_and_reports_probability() {
        let mut p = AiPrediction::face_probabilities(
            "m", "1", "w1",
            PredictionEntity::for_geometry(1).with_face(2),
            vec!["drilling".into(), "milling".into()],
            vec![0.8, 0.2],
            1.25,
            "logits",
        )
        .unwrap();
        p.input_source = "xde_fallback".into();
        p.evidence = vec!["DFM 识别到孔特征".into()];
        p.verification_status = VerificationStatus::EvidenceSupported;
        p.dfm_rule_id = Some("hole_edge_distance".into());
        assert!(p.validate().is_ok());
        let record = p.unified_record();
        assert!((record["Probability"].as_f64().unwrap() - 0.8).abs() < 1e-5);
        assert_eq!(record["InputSource"], "xde_fallback");
        assert_eq!(record["VerificationStatus"], "evidence_supported");
        assert_eq!(record["DfmRuleId"], "hole_edge_distance");
        assert_eq!(record["ElapsedTime"], 1.25);
        p.value = PredictionValue::Unavailable;
        assert!(p.validate().is_err());
    }
}
