//! 模型与权重注册表（第二阶段 2.3）。
//!
//! 注册表只描述模型与权重，不加载任何模型；权重文件按需在
//! [`crate::manufacturing::runtime::InferenceRuntime`] 中加载并缓存。
use crate::manufacturing::prediction::{PredictionGranularity, PredictionTask};
use anyhow::{bail, ensure, Context, Result};
use serde::{Deserialize, Serialize};
use sha1::{Digest, Sha1};
use std::path::{Path, PathBuf};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WeightFormat {
    Safetensors,
    PytorchPth,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct WeightSpec {
    /// 相对模型根目录的文件名。
    pub file: String,
    pub format: WeightFormat,
    /// 期望字节数；`None` 表示尚未固定（视为不可用）。
    pub size_bytes: Option<u64>,
    /// 期望 SHA-1；`None` 表示尚未固定（视为不可用）。
    pub sha1: Option<String>,
}

/// 不可用原因分类。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AvailabilityGap {
    /// 权重文件未提供。
    WeightsMissing,
    /// 权重文件存在但大小或摘要不匹配。
    WeightsIntegrityMismatch,
    /// 上游只提供基础预训练权重，未发布下游任务头。
    TaskHeadNotTrained,
    /// 上游公开数据集无法获取。
    DatasetUnavailable,
    /// 上游仓库不存在可迁移的网络代码/权重。
    UpstreamHasNoNetwork,
    /// 因依赖或许可证限制被隔离。
    Isolated,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum ModelAvailability {
    Available { weights_path: String, size_bytes: u64, sha1: String },
    Unavailable { gap: AvailabilityGap, detail: String },
}

impl ModelAvailability {
    pub fn is_available(&self) -> bool {
        matches!(self, Self::Available { .. })
    }
}

/// 模型静态描述。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModelDescriptor {
    pub id: String,
    pub name: String,
    pub version: String,
    pub tasks: Vec<PredictionTask>,
    pub granularity: PredictionGranularity,
    pub weights: Option<WeightSpec>,
    pub source_repo: String,
    pub source_license: String,
    pub upstream_commit: Option<String>,
    pub applicable_processes: Vec<String>,
    /// 已知的静态缺口（例如上游从未发布任务权重）；`Some` 时即使存在同名文件也不启用。
    pub known_gap: Option<AvailabilityGap>,
    pub notes: String,
    /// 是否通过本仓库验证。未验证的模型不得默认启用。
    pub validated: bool,
    pub default_enabled: bool,
}

#[derive(Clone, Debug)]
pub struct ModelRegistry {
    root: PathBuf,
    models: Vec<ModelDescriptor>,
}

impl ModelRegistry {
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into(), models: Vec::new() }
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    pub fn register(&mut self, descriptor: ModelDescriptor) -> Result<()> {
        ensure!(!descriptor.id.trim().is_empty(), "model id required");
        if self.models.iter().any(|m| m.id == descriptor.id) {
            bail!("duplicate model id {}", descriptor.id);
        }
        ensure!(!descriptor.tasks.is_empty(), "model {} has no tasks", descriptor.id);
        Ok(self.models.push(descriptor))
    }

    pub fn get(&self, id: &str) -> Option<&ModelDescriptor> {
        self.models.iter().find(|m| m.id == id)
    }

    pub fn list(&self) -> &[ModelDescriptor] {
        &self.models
    }

    pub fn availability(&self, id: &str) -> Result<ModelAvailability> {
        let descriptor = self.get(id).with_context(|| format!("unknown model {id}"))?;
        Ok(self.resolve(descriptor))
    }

    pub fn resolve(&self, descriptor: &ModelDescriptor) -> ModelAvailability {
        if let Some(gap) = descriptor.known_gap {
            return ModelAvailability::Unavailable { gap, detail: descriptor.notes.clone() };
        }
        let Some(spec) = &descriptor.weights else {
            return ModelAvailability::Unavailable {
                gap: AvailabilityGap::WeightsMissing,
                detail: "未登记权重文件".into(),
            };
        };
        let (Some(expected_size), Some(expected_sha1)) = (spec.size_bytes, spec.sha1.as_deref()) else {
            return ModelAvailability::Unavailable {
                gap: AvailabilityGap::WeightsMissing,
                detail: format!("权重 {} 尚未固定大小与摘要", spec.file),
            };
        };
        let path = self.root.join(&spec.file);
        let Ok(meta) = std::fs::metadata(&path) else {
            return ModelAvailability::Unavailable {
                gap: AvailabilityGap::WeightsMissing,
                detail: format!("缺少权重文件 {}", path.display()),
            };
        };
        if meta.len() != expected_size {
            return ModelAvailability::Unavailable {
                gap: AvailabilityGap::WeightsIntegrityMismatch,
                detail: format!(
                    "权重 {} 大小 {} 与登记 {} 不一致",
                    path.display(),
                    meta.len(),
                    expected_size
                ),
            };
        }
        match file_sha1(&path) {
            Ok(actual) if actual == expected_sha1 => ModelAvailability::Available {
                weights_path: path.display().to_string(),
                size_bytes: expected_size,
                sha1: actual,
            },
            Ok(actual) => ModelAvailability::Unavailable {
                gap: AvailabilityGap::WeightsIntegrityMismatch,
                detail: format!("权重 {} 摘要 {actual} 与登记 {expected_sha1} 不一致", path.display()),
            },
            Err(error) => ModelAvailability::Unavailable {
                gap: AvailabilityGap::WeightsIntegrityMismatch,
                detail: format!("权重读取失败：{error}"),
            },
        }
    }

    /// 内置制造 AI 模型清单。缺口与来源见 `docs/ai/phase1-audit.md`。
    pub fn builtin(root: impl Into<PathBuf>) -> Self {
        let mut registry = Self::new(root);
        for descriptor in builtin_descriptors() {
            registry.models.push(descriptor);
        }
        registry
    }
}

pub fn file_sha1(path: &Path) -> Result<String> {
    use std::io::Read;
    let mut file = std::fs::File::open(path)?;
    let mut hash = Sha1::new();
    let mut buf = [0u8; 65536];
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hash.update(&buf[..n]);
    }
    Ok(format!("{:x}", hash.finalize()))
}

fn descriptor(
    id: &str,
    name: &str,
    version: &str,
    tasks: &[PredictionTask],
    granularity: PredictionGranularity,
    source_repo: &str,
    source_license: &str,
    applicable_processes: &[&str],
    known_gap: Option<AvailabilityGap>,
    notes: &str,
) -> ModelDescriptor {
    ModelDescriptor {
        id: id.into(),
        name: name.into(),
        version: version.into(),
        tasks: tasks.to_vec(),
        granularity,
        weights: None,
        source_repo: source_repo.into(),
        source_license: source_license.into(),
        upstream_commit: None,
        applicable_processes: applicable_processes.iter().map(|s| s.to_string()).collect(),
        known_gap,
        notes: notes.into(),
        validated: false,
        default_enabled: false,
    }
}

/// 内置描述清单。`process-gnn` 的权重规格在训练完成后由
/// [`process_gnn::weight_spec`] 提供，避免在此处硬编码摘要。
pub fn builtin_descriptors() -> Vec<ModelDescriptor> {
    let gnn_repo = "https://github.com/mahu95/Deep-Transfer-Learning-with-Graph-Neural-Networks-for-the-Selection-of-Manufacturing-Processes";
    let virl_repo = "https://github.com/parksandrecfan/VIRL";
    let bendfm_repo = "https://github.com/UGent-CVAMO/bendfm";

    let mut process = descriptor(
        "process-gnn",
        "制造工艺选择 GNN（面级）",
        "0.1.0",
        &[PredictionTask::ManufacturingProcess],
        PredictionGranularity::Face,
        gnn_repo,
        "Apache-2.0",
        &["cnc_machining", "injection_molding", "sheet_metal", "additive_manufacturing", "investment_casting"],
        None,
        "上游仓库只包含合成数据集生成器（无网络结构、无训练脚本、无公开权重）。本模型为在生成器产出的数据上新建并训练的面级图神经网络；测试集面级准确率 0.4367、macro-F1 0.2826（多数类基线 0.399），精度有限，仅作基线能力。规格与精度见 AAG-rs docs/ai/phase1-audit.md 与 phase3-process-gnn.md。",
    );
    process.weights = Some(crate::manufacturing::process_gnn::weight_spec());
    process.validated = crate::manufacturing::process_gnn::VALIDATED;
    process.default_enabled = crate::manufacturing::process_gnn::VALIDATED;
    process.upstream_commit = Some(crate::manufacturing::process_gnn::TRAINING_PROTOCOL_VERSION.into());

    let virl_detail = "上游仓库不含任何权重；基础预训练权重与四项任务仿真标签仅托管于 CMU Box 共享链接，本机访问返回 HTTP 502（代理 CONNECT 失败）；且上游未发布四项下游任务头权重（few_shot_exp.py 需在任务标签上自行训练线性/微调头）。按任务书隔离该模块，不输出预测值。";
    let virl_tasks = [
        (
            "virl-cnc-time",
            "VIRL CNC 加工时间预测",
            PredictionTask::CncMachiningTime,
            "CNC 加工时间",
        ),
        (
            "virl-additive-time",
            "VIRL 增材制造时间预测",
            PredictionTask::AdditivePrintTime,
            "增材制造时间",
        ),
        (
            "virl-residual-stress",
            "VIRL 残余应力预测",
            PredictionTask::ResidualStress,
            "残余应力",
        ),
        (
            "virl-recoat-collision",
            "VIRL 铺粉碰撞风险预测",
            PredictionTask::PowderRecoatCollision,
            "铺粉碰撞风险",
        ),
    ];
    let mut out = vec![process];
    for (id, name, task, label) in virl_tasks {
        let mut d = descriptor(
            id,
            name,
            "0.1.0",
            &[task],
            PredictionGranularity::Part,
            virl_repo,
            "MITNC-1.0 (MIT + No CLAUDE)",
            &[task.default_process()],
            Some(AvailabilityGap::TaskHeadNotTrained),
            &format!("{label}：{virl_detail}"),
        );
        d.notes = format!("{label}：{virl_detail}");
        out.push(d);
    }

    let bendfm_detail = "上游仓库不含预训练权重，只提供 UV-Net 训练脚本（需 DGL/PyTorch Lightning）；BenDFM 与 BenDFM-U 数据集（20,000 零件，data.tar.gz 3,136,781,782 字节）托管于 Zenodo，本机实测下载约 54 KB/s（约 16 小时），未在本次开发窗口内获取；仓库仅附带 5 个示例零件。按任务书隔离，不输出预测值。";
    for (id, name, task, label) in [
        ("bendfm-feasibility", "BenDFM 折弯可行性预测", PredictionTask::BendFeasibility, "折弯可行性"),
        ("bendfm-tool-collision", "BenDFM 折弯碰撞预测", PredictionTask::BendCollision, "折弯工艺碰撞"),
        ("bendfm-unfold-overlap", "BenDFM-U 展开重叠预测", PredictionTask::UnfoldOverlap, "展开重叠"),
    ] {
        let d = descriptor(
            id,
            name,
            "0.1.0",
            &[task],
            PredictionGranularity::Part,
            bendfm_repo,
            "MIT",
            &[task.default_process()],
            Some(AvailabilityGap::DatasetUnavailable),
            &format!("{label}：{bendfm_detail}"),
        );
        out.push(d);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_registry_lists_all_eight_tasks_and_reports_gaps() {
        let dir = std::env::temp_dir().join(format!("aag-ai-registry-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let registry = ModelRegistry::builtin(&dir);
        let tasks: std::collections::HashSet<_> =
            registry.list().iter().flat_map(|m| m.tasks.iter().copied()).collect();
        assert_eq!(tasks.len(), 8);
        for id in [
            "virl-cnc-time",
            "virl-additive-time",
            "virl-residual-stress",
            "virl-recoat-collision",
            "bendfm-feasibility",
            "bendfm-tool-collision",
            "bendfm-unfold-overlap",
        ] {
            let availability = registry.availability(id).unwrap();
            assert!(!availability.is_available(), "{id} must be isolated until weights exist");
            assert!(!registry.get(id).unwrap().default_enabled);
        }
        assert!(registry.availability("unknown").is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn weight_integrity_is_verified_before_model_is_available() {
        let dir = std::env::temp_dir().join(format!("aag-ai-weight-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("w.bin");
        std::fs::write(&path, b"abcdef").unwrap();
        let sha = file_sha1(&path).unwrap();
        let mut registry = ModelRegistry::new(&dir);
        let mut d = descriptor(
            "m",
            "m",
            "1",
            &[PredictionTask::UnfoldOverlap],
            PredictionGranularity::Part,
            "repo",
            "MIT",
            &["sheet_metal"],
            None,
            "test",
        );
        d.weights = Some(WeightSpec { file: "w.bin".into(), format: WeightFormat::Safetensors, size_bytes: Some(6), sha1: Some(sha) });
        registry.register(d.clone()).unwrap();
        assert!(matches!(registry.availability("m").unwrap(), ModelAvailability::Available { .. }));
        assert!(registry.register(d.clone()).is_err(), "duplicate id must be rejected");

        d.id = "bad-size".into();
        d.weights = Some(WeightSpec { file: "w.bin".into(), format: WeightFormat::Safetensors, size_bytes: Some(7), sha1: Some("0".repeat(40)) });
        registry.register(d.clone()).unwrap();
        let a = registry.availability("bad-size").unwrap();
        assert!(matches!(a, ModelAvailability::Unavailable { gap: AvailabilityGap::WeightsIntegrityMismatch, .. }));

        d.id = "missing".into();
        d.weights = Some(WeightSpec { file: "nope.bin".into(), format: WeightFormat::Safetensors, size_bytes: Some(6), sha1: Some("0".repeat(40)) });
        registry.register(d).unwrap();
        let a = registry.availability("missing").unwrap();
        assert!(matches!(a, ModelAvailability::Unavailable { gap: AvailabilityGap::WeightsMissing, .. }));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
