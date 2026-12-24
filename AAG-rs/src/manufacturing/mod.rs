//! 制造 AI 模块（第二至第五阶段）。
//!
//! 现有 AAGNet 加工特征识别位于 crate 根的 [`crate::model`] / [`crate::graph`]，
//! 保持原版结构、权重与结果不变；本模块是并列新增的制造 AI 能力：
//!
//! - [`prediction`]：统一 AI 结果接口（粒度、实体、状态、失败原因）；
//! - [`registry`]：模型与权重注册表（按需探测权重完整性，缺口显式标注）；
//! - [`runtime`]：按需加载、缓存、取消与失败隔离的推理运行时；
//! - [`process_gnn`]：面级制造工艺选择 GNN（Rust/Candle 推理）。
//!
//! VIRL 与 BenDFM / BenDFM-U 因上游权重/数据集不可获取，在注册表中以显式缺口
//! 注册并隔离（不注册加载器，不输出预测值）；详见 `docs/ai/phase1-audit.md`。
pub mod prediction;
pub mod process_gnn;
pub mod registry;
pub mod router;
pub mod runtime;

pub use prediction::{
    AiPrediction, PredictionEntity, PredictionGranularity, PredictionStatus, PredictionTask,
    PredictionValue, VerificationStatus,
};
pub use registry::{
    manifest_path, file_sha256, AssetCheck, AvailabilityGap, ManifestEntry, ModelAvailability,
    ModelDescriptor, ModelManifest, ModelRegistry, ModelStatus, WeightFormat, WeightSpec,
};
pub use router::{
    model_statuses, process_from_dfm, process_supports_task, route, RouteDecision,
    RouteStatus, RouterProcess, TaskGeometryRequirements,
};
pub use runtime::{InferenceRequest, InferenceRuntime, ModelLoader, Predictor};

/// 创建内置注册表并绑定已实现模型的加载器。
pub fn builtin_runtime(model_root: impl Into<std::path::PathBuf>) -> InferenceRuntime {
    let mut runtime = InferenceRuntime::new(ModelRegistry::builtin(model_root));
    runtime.register_loader(
        "process-gnn",
        std::sync::Arc::new(|path: &std::path::Path, _descriptor: &ModelDescriptor| {
            let predictor = process_gnn::ProcessGnnPredictor::from_weights("process-gnn", path)?;
            Ok(std::sync::Arc::new(predictor) as std::sync::Arc<dyn Predictor>)
        }),
    );
    runtime
}
