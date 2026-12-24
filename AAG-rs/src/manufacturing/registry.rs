//! 模型与权重注册表（第二阶段 2.3）。
//!
//! 注册表只描述模型与权重，不加载任何模型；权重文件按需在
//! [`crate::manufacturing::runtime::InferenceRuntime`] 中加载并缓存。
use crate::manufacturing::prediction::{PredictionGranularity, PredictionTask};
use anyhow::{bail, ensure, Context, Result};
use serde::{Deserialize, Serialize};
use sha1::{Digest, Sha1};
use sha2::Sha256;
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
    /// 期望 SHA-256；`None` 时兼容仅登记 SHA-1 的既有权重。
    #[serde(default)]
    pub sha256: Option<String>,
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
    /// 权重文件存在但反序列化/结构校验失败。
    InvalidWeights,
    /// 没有已注册的 Rust Predictor 加载器。
    PredictorUnavailable,
    /// 输入协议不匹配（如用机加工面图喂给钣金模型）。
    InputUnsupported,
    /// 权重与推理器已具备，但尚未完成独立验证。
    ValidationPending,
}

/// 面向 UI 与报告的运行时模型状态（与数据集缺口分开判断）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ModelStatus {
    DatasetUnavailable,
    WeightsUnavailable,
    TaskHeadNotTrained,
    PredictorUnavailable,
    InvalidWeights,
    InputUnsupported,
    ValidationPending,
    Validated,
    Ready,
}

impl ModelStatus {
    pub fn is_runnable(self) -> bool {
        matches!(self, Self::Validated | Self::Ready)
    }

    pub fn label_zh(self) -> &'static str {
        match self {
            Self::DatasetUnavailable => "数据集不可用",
            Self::WeightsUnavailable => "权重未安装",
            Self::TaskHeadNotTrained => "任务头未训练",
            Self::PredictorUnavailable => "推理器不可用",
            Self::InvalidWeights => "权重损坏",
            Self::InputUnsupported => "输入不适用",
            Self::ValidationPending => "待验证",
            Self::Validated => "已验证",
            Self::Ready => "可运行",
        }
    }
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

    /// 运行状态由实际权重、推理器与验证记录计算；原始训练数据集缺失不会
    /// 永久阻断已经具备有效权重和推理能力的模型。
    pub fn status(&self, id: &str, has_predictor: bool) -> ModelStatus {
        let Ok(descriptor) = self.get(id).ok_or(()) else {
            return ModelStatus::WeightsUnavailable;
        };
        let availability = self.resolve(descriptor);
        if !availability.is_available() {
            return match availability {
                ModelAvailability::Unavailable { gap, .. } => match gap {
                    AvailabilityGap::WeightsIntegrityMismatch | AvailabilityGap::InvalidWeights => {
                        ModelStatus::InvalidWeights
                    }
                    AvailabilityGap::WeightsMissing => match descriptor.known_gap {
                        Some(AvailabilityGap::DatasetUnavailable) => ModelStatus::DatasetUnavailable,
                        Some(AvailabilityGap::TaskHeadNotTrained) => ModelStatus::TaskHeadNotTrained,
                        Some(AvailabilityGap::ValidationPending) => ModelStatus::ValidationPending,
                        _ => ModelStatus::WeightsUnavailable,
                    },
                    AvailabilityGap::TaskHeadNotTrained => ModelStatus::TaskHeadNotTrained,
                    AvailabilityGap::DatasetUnavailable => ModelStatus::DatasetUnavailable,
                    AvailabilityGap::PredictorUnavailable => ModelStatus::PredictorUnavailable,
                    AvailabilityGap::InputUnsupported => ModelStatus::InputUnsupported,
                    AvailabilityGap::ValidationPending => ModelStatus::ValidationPending,
                    _ => ModelStatus::WeightsUnavailable,
                },
                ModelAvailability::Available { .. } => unreachable!(),
            };
        }
        if !has_predictor {
            return ModelStatus::PredictorUnavailable;
        }
        if descriptor.validated {
            ModelStatus::Validated
        } else {
            ModelStatus::Ready
        }
    }

    pub fn resolve(&self, descriptor: &ModelDescriptor) -> ModelAvailability {
        // `known_gap` records an upstream dataset/training deficit; it is not a
        // permanent runtime kill switch. Runtime availability depends on the
        // actual weights and predictor.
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
        let actual_sha1 = match file_sha1(&path) {
            Ok(actual) => actual,
            Err(error) => {
                return ModelAvailability::Unavailable {
                    gap: AvailabilityGap::WeightsIntegrityMismatch,
                    detail: format!("权重读取失败：{error}"),
                }
            }
        };
        let sha256_ok = match spec.sha256.as_deref() {
            Some(expected_sha256) => match file_sha256(&path) {
                Ok(actual) if actual == expected_sha256 => true,
                Ok(actual) => {
                    return ModelAvailability::Unavailable {
                        gap: AvailabilityGap::WeightsIntegrityMismatch,
                        detail: format!("权重 {} SHA-256 {actual} 与登记 {expected_sha256} 不一致", path.display()),
                    }
                }
                Err(error) => {
                    return ModelAvailability::Unavailable {
                        gap: AvailabilityGap::WeightsIntegrityMismatch,
                        detail: format!("权重 SHA-256 读取失败：{error}"),
                    }
                }
            },
            None => true, // 兼容仅登记 SHA-1 的既有权重
        };
        if sha256_ok && actual_sha1 == expected_sha1 {
            ModelAvailability::Available {
                weights_path: path.display().to_string(),
                size_bytes: expected_size,
                sha1: actual_sha1,
            }
        } else {
            ModelAvailability::Unavailable {
                gap: AvailabilityGap::WeightsIntegrityMismatch,
                detail: format!("权重 {} SHA-1 {actual_sha1} 与登记 {expected_sha1} 不一致", path.display()),
            }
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

pub fn file_sha256(path: &Path) -> Result<String> {
    use std::io::Read;
    let mut file = std::fs::File::open(path)?;
    let mut hash = Sha256::new();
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

/// 模型资产清单（离线安装检查与版本管理）。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModelManifest {
    pub schema: String,
    #[serde(default)]
    pub updated: String,
    #[serde(default)]
    pub offline_runtime: bool,
    #[serde(default)]
    pub production_requires_python: bool,
    pub models: Vec<ManifestEntry>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ManifestEntry {
    pub id: String,
    #[serde(default)]
    pub version: Option<String>,
    #[serde(default)]
    pub file: Option<String>,
    #[serde(default)]
    pub size_bytes: Option<u64>,
    #[serde(default)]
    pub sha1: Option<String>,
    #[serde(default)]
    pub sha256: Option<String>,
    #[serde(default)]
    pub status: Option<String>,
    #[serde(default)]
    pub gap: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub training_record: Option<String>,
}

/// 资产安装检查结果：逐模型给出实际摘要、缺口与是否可离线运行。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AssetCheck {
    pub id: String,
    pub installed: bool,
    pub integrity_ok: bool,
    pub sha1: Option<String>,
    pub sha256: Option<String>,
    pub gap: Option<String>,
    pub detail: String,
}

impl ModelManifest {
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("读取模型清单失败：{}", path.display()))?;
        let manifest: Self = serde_json::from_str(&text)
            .with_context(|| format!("解析模型清单失败：{}", path.display()))?;
        ensure!(manifest.schema == "drafton.manufacturing.model-manifest.v1", "unsupported manifest schema");
        Ok(manifest)
    }

    /// 按清单核对已安装权重与声明缺口（不联网、不自动下载）。
    pub fn check_installed(&self, root: &Path) -> Vec<AssetCheck> {
        self.models.iter().map(|entry| {
            let (Some(file), Some(expected_size)) = (entry.file.as_deref(), entry.size_bytes) else {
                return AssetCheck {
                    id: entry.id.clone(),
                    installed: false,
                    integrity_ok: false,
                    sha1: None,
                    sha256: None,
                    gap: entry.gap.clone().or_else(|| entry.status.clone()),
                    detail: entry.reason.clone().unwrap_or_else(|| "未安装权重".into()),
                };
            };
            let path = root.join(file);
            let Ok(meta) = std::fs::metadata(&path) else {
                return AssetCheck {
                    id: entry.id.clone(),
                    installed: false,
                    integrity_ok: false,
                    sha1: None,
                    sha256: None,
                    gap: entry.gap.clone(),
                    detail: format!("缺少权重文件 {}", path.display()),
                };
            };
            let actual_sha1 = file_sha1(&path).ok();
            let actual_sha256 = file_sha256(&path).ok();
            let sha1_ok = entry.sha1.as_deref().map(|expected| actual_sha1.as_deref() == Some(expected)).unwrap_or(true);
            let sha256_ok = entry.sha256.as_deref().map(|expected| actual_sha256.as_deref() == Some(expected)).unwrap_or(true);
            let integrity_ok = meta.len() == expected_size && sha1_ok && sha256_ok;
            let detail = if integrity_ok {
                format!("{} 已安装并通过完整性校验（{} 字节）", path.display(), expected_size)
            } else {
                format!("{} 完整性校验失败（大小 {} vs {}，SHA-1 匹配={}，SHA-256 匹配={}）",
                    path.display(), meta.len(), expected_size, sha1_ok, sha256_ok)
            };
            AssetCheck {
                id: entry.id.clone(),
                installed: true,
                integrity_ok,
                sha1: actual_sha1,
                sha256: actual_sha256,
                gap: if integrity_ok { None } else { Some("WeightsIntegrityMismatch".into()) },
                detail,
            }
        }).collect()
    }
}

/// 默认模型清单路径：模型根目录 / manufacturing/model-manifest.json。
pub fn manifest_path(root: &Path) -> PathBuf {
    root.join("manufacturing").join("model-manifest.json")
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
        &["cnc_machining"],
        None,
        "上游仓库只包含合成数据集生成器（无网络结构、无训练脚本、无公开权重）。本模型为在生成器产出的数据上新建并训练的面级 9 类减材加工工步分类网络，仅适用于 CNC 机加工；测试集面级准确率 0.4367、macro-F1 0.2826（多数类基线 0.399），精度有限，仅作基线能力。规格与精度见 AAG-rs docs/ai/phase1-audit.md 与 phase3-process-gnn.md。",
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
        d.weights = Some(WeightSpec { file: "w.bin".into(), format: WeightFormat::Safetensors, size_bytes: Some(6), sha1: Some(sha), sha256: None });
        registry.register(d.clone()).unwrap();
        assert!(matches!(registry.availability("m").unwrap(), ModelAvailability::Available { .. }));
        assert!(registry.register(d.clone()).is_err(), "duplicate id must be rejected");

        d.id = "bad-size".into();
        d.weights = Some(WeightSpec { file: "w.bin".into(), format: WeightFormat::Safetensors, size_bytes: Some(7), sha1: Some("0".repeat(40)), sha256: None });
        registry.register(d.clone()).unwrap();
        let a = registry.availability("bad-size").unwrap();
        assert!(matches!(a, ModelAvailability::Unavailable { gap: AvailabilityGap::WeightsIntegrityMismatch, .. }));

        d.id = "missing".into();
        d.weights = Some(WeightSpec { file: "nope.bin".into(), format: WeightFormat::Safetensors, size_bytes: Some(6), sha1: Some("0".repeat(40)), sha256: None });
        registry.register(d).unwrap();
        let a = registry.availability("missing").unwrap();
        assert!(matches!(a, ModelAvailability::Unavailable { gap: AvailabilityGap::WeightsMissing, .. }));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn manifest_verifies_sha1_and_sha256_and_reports_real_gaps() {
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets");
        let manifest = ModelManifest::load(&manifest_path(&assets)).unwrap();
        let checks = manifest.check_installed(&assets);
        assert_eq!(checks.len(), manifest.models.len());
        let gnn = checks.iter().find(|c| c.id == "process-gnn").unwrap();
        assert!(gnn.installed && gnn.integrity_ok, "{}", gnn.detail);
        assert_eq!(gnn.sha1.as_deref(), Some("914d8685107c0d3be57c6b73dfe5db2d56cd8e7e"));
        assert_eq!(gnn.sha256.as_deref(), Some("67287657ff839314087bceb643cab9fedeb49af90f36e1fa7f785e4e5f2bbe52"));
        for check in checks.iter().filter(|c| c.id != "process-gnn") {
            assert!(!check.installed, "{} should not be installed without real weights", check.id);
            assert!(check.gap.is_some(), "{} must declare a real gap", check.id);
        }
    }
}
