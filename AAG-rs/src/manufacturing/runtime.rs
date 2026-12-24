//! 推理调度、按需加载与缓存（第二阶段 2.3 / 2.4）。
//!
//! 规则：
//! - 不在启动时加载任何模型；`run` 首次调用时才加载。
//! - 权重不可用（缺失、摘要不符、上游未发布）时不执行任何推理，返回带失败原因的
//!   [`AiPrediction`]，不输出猜测值。
//! - 缓存键包含模型 id、模型版本、权重版本、几何版本、装配实例、制造参数签名与
//!   输入指纹；制造方向/设备/参数变化会自然失效。
//! - 推理过程可被 [`AtomicBool`] 取消令牌中断（预测器按块检查）。
    use crate::manufacturing::prediction::{
        AiPrediction, PredictionEntity, PredictionStatus, PredictionTask, VerificationStatus,
    };
use crate::manufacturing::registry::{ModelAvailability, ModelDescriptor, ModelRegistry};
use anyhow::{bail, ensure, Context, Result};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

/// 一次推理请求。`payload` 是模型专属输入（如面级图特征），由适配层构造。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct InferenceRequest {
    pub task: PredictionTask,
    pub entity: PredictionEntity,
    /// 几何版本签名（面/边拓扑与几何属性的摘要）。
    pub geometry_signature: String,
    /// 制造条件签名（工艺、材料、设备、方向、阈值等）。
    pub context_signature: String,
    /// 制造参数原文，随结果一并写入报告。
    pub parameters: BTreeMap<String, serde_json::Value>,
    /// 调用方已知缺失的输入条件；非空时直接返回 `InvalidInput`。
    pub missing_inputs: Vec<String>,
    /// 输入数据指纹（payload 摘要），用于缓存区分不同几何/特征内容。
    pub input_fingerprint: String,
    /// 精确几何输入来源（如 cad_ir_brep_payload / xde_fallback）。
    pub input_source: String,
    /// 模型专属输入。
    pub payload: serde_json::Value,
}

impl InferenceRequest {
    pub fn new(task: PredictionTask, entity: PredictionEntity) -> Self {
        Self {
            task,
            entity,
            geometry_signature: String::new(),
            context_signature: String::new(),
            parameters: BTreeMap::new(),
            missing_inputs: Vec::new(),
            input_fingerprint: String::new(),
            input_source: String::new(),
            payload: serde_json::Value::Null,
        }
    }

    pub fn with_geometry(mut self, signature: impl Into<String>) -> Self {
        self.geometry_signature = signature.into();
        self
    }
    pub fn with_context(mut self, signature: impl Into<String>) -> Self {
        self.context_signature = signature.into();
        self
    }
    pub fn with_parameters(mut self, parameters: BTreeMap<String, serde_json::Value>) -> Self {
        self.parameters = parameters;
        self
    }
    pub fn with_payload(mut self, payload: serde_json::Value, fingerprint: impl Into<String>) -> Self {
        self.payload = payload;
        self.input_fingerprint = fingerprint.into();
        self
    }
    pub fn with_missing(mut self, missing: impl Into<String>) -> Self {
        self.missing_inputs.push(missing.into());
        self
    }
    pub fn with_input_source(mut self, source: impl Into<String>) -> Self {
        self.input_source = source.into();
        self
    }
}

/// 模型推理器。实现必须线程安全；推理期间按需检查 `cancel`。
pub trait Predictor: Send + Sync {
    fn model_id(&self) -> &str;
    fn weights_version(&self) -> &str;
    fn predict(&self, request: &InferenceRequest, cancel: &AtomicBool) -> Result<Vec<AiPrediction>>;
}

pub type ModelLoader =
    Arc<dyn Fn(&Path, &ModelDescriptor) -> Result<Arc<dyn Predictor>> + Send + Sync>;

struct LoadedModel {
    weights_version: String,
    predictor: Arc<dyn Predictor>,
}

const DEFAULT_CACHE_CAPACITY: usize = 128;
/// Bumped whenever the input tensor/graph protocol changes.
pub const INPUT_SCHEMA_VERSION: &str = "process-graph-v1";

/// 运行时：持有注册表、已加载模型与结果缓存。
pub struct InferenceRuntime {
    registry: ModelRegistry,
    loaders: HashMap<String, ModelLoader>,
    loaded: Mutex<HashMap<String, LoadedModel>>,
    cache: Mutex<HashMap<String, Vec<AiPrediction>>>,
    cache_order: Mutex<Vec<String>>,
    cache_capacity: usize,
    load_count: AtomicU64,
    cache_hits: AtomicU64,
    cache_misses: AtomicU64,
}

impl InferenceRuntime {
    pub fn new(registry: ModelRegistry) -> Self {
        Self {
            registry,
            loaders: HashMap::new(),
            loaded: Mutex::new(HashMap::new()),
            cache: Mutex::new(HashMap::new()),
            cache_order: Mutex::new(Vec::new()),
            cache_capacity: DEFAULT_CACHE_CAPACITY,
            load_count: AtomicU64::new(0),
            cache_hits: AtomicU64::new(0),
            cache_misses: AtomicU64::new(0),
        }
    }

    /// 注册模型工厂（按模型 id 绑定权重加载逻辑）。
    pub fn register_loader(&mut self, model_id: impl Into<String>, loader: ModelLoader) {
        self.loaders.insert(model_id.into(), loader);
    }

    pub fn registry(&self) -> &ModelRegistry {
        &self.registry
    }

    pub fn model_descriptor(&self, model_id: &str) -> Result<&ModelDescriptor> {
        self.registry.get(model_id).with_context(|| format!("unknown model {model_id}"))
    }

    pub fn availability(&self, model_id: &str) -> Result<ModelAvailability> {
        self.registry.availability(model_id)
    }

    pub fn is_loaded(&self, model_id: &str) -> bool {
        self.loaded.lock().unwrap().contains_key(model_id)
    }

    pub fn has_loader(&self, model_id: &str) -> bool {
        self.loaders.contains_key(model_id)
    }

    pub fn loaded_models(&self) -> Vec<String> {
        let mut ids: Vec<_> = self.loaded.lock().unwrap().keys().cloned().collect();
        ids.sort();
        ids
    }

    pub fn load_count(&self) -> u64 {
        self.load_count.load(Ordering::SeqCst)
    }

    pub fn cache_stats(&self) -> (u64, u64) {
        (self.cache_hits.load(Ordering::SeqCst), self.cache_misses.load(Ordering::SeqCst))
    }

    /// 按需加载权重；权重不可用或未注册加载器时返回错误。
    pub fn load_model(&self, model_id: &str) -> Result<()> {
        if self.is_loaded(model_id) {
            return Ok(());
        }
        let descriptor = self.model_descriptor(model_id)?;
        let availability = self.registry.resolve(descriptor);
        let ModelAvailability::Available { weights_path, .. } = availability else {
            bail!("模型 {model_id} 不可用：{}", availability_detail(&availability));
        };
        let loader = self
            .loaders
            .get(model_id)
            .with_context(|| format!("模型 {model_id} 尚未注册推理加载器"))?
            .clone();
        let predictor = loader(Path::new(&weights_path), descriptor)?;
        ensure!(predictor.model_id() == model_id, "predictor model id mismatch");
        self.loaded.lock().unwrap().insert(
            model_id.to_string(),
            LoadedModel { weights_version: predictor.weights_version().to_string(), predictor },
        );
        self.load_count.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }

    /// 释放已加载模型（关闭或切换权重后可调用）。
    pub fn unload_model(&self, model_id: &str) -> bool {
        let removed = self.loaded.lock().unwrap().remove(model_id).is_some();
        if removed {
            self.invalidate_cache();
        }
        removed
    }

    pub fn unload_all(&self) {
        self.loaded.lock().unwrap().clear();
        self.invalidate_cache();
    }

    pub fn invalidate_cache(&self) {
        self.cache.lock().unwrap().clear();
        self.cache_order.lock().unwrap().clear();
    }

    pub fn new_cancel_token() -> Arc<AtomicBool> {
        Arc::new(AtomicBool::new(false))
    }

    fn cache_key(&self, model_id: &str, weights_version: &str, request: &InferenceRequest) -> String {
        let descriptor = self.registry.get(model_id);
        let model_version = descriptor.map(|d| d.version.as_str()).unwrap_or("");
        format!(
            "{model_id}\u{1f}{model_version}\u{1f}{weights_version}\u{1f}{INPUT_SCHEMA_VERSION}\u{1f}{}\u{1f}{:?}\u{1f}{:?}\u{1f}{:?}\u{1f}{:?}\u{1f}{:?}\u{1f}{}\u{1f}{}\u{1f}{}",
            request.task.key(),
            request.entity.geometry_id,
            request.entity.definition_id,
            request.entity.occurrence_id,
            request.entity.topology_id,
            request.entity.feature_id,
            request.geometry_signature,
            request.context_signature,
            request.input_fingerprint,
        )
    }

    /// 执行一次推理，返回统一结果列表（面级模型每个面一条；零件级模型一条）。
    ///
    /// 以下情形不视为调用错误，而是返回带 `failure_reason` 的失败/无效结果，
    /// 以便界面与报告统一呈现：
    /// - 模型权重不可用；
    /// - 请求任务不属于该模型；
    /// - `missing_inputs` 非空；
    /// - 推理被取消；
    /// - 推理器返回错误。
    pub fn run(
        &self,
        model_id: &str,
        request: &InferenceRequest,
        cancel: &AtomicBool,
    ) -> Result<Vec<AiPrediction>> {
        let descriptor = self.model_descriptor(model_id)?;
        let model_version = descriptor.version.clone();
        let weights_version = descriptor
            .weights
            .as_ref()
            .and_then(|w| w.sha1.clone())
            .unwrap_or_else(|| "none".into());
        let fail = |status: PredictionStatus, reason: String, verification: VerificationStatus| -> Vec<AiPrediction> {
            let mut p = AiPrediction::failure(
                request.task,
                model_id,
                &model_version,
                &weights_version,
                status,
                reason,
            );
            p.entity = part_level_entity(&request.entity, request.task);
            p.granularity = request.task.granularity();
            p.parameters = request.parameters.clone();
            p.input_source = request.input_source.clone();
            p.applicable_process = Some(request.task.default_process().into());
            p.verification_status = verification;
            vec![p]
        };

        if !descriptor.tasks.contains(&request.task) {
            return Ok(fail(
                PredictionStatus::InvalidInput,
                format!("模型 {model_id} 不支持任务 {}", request.task.key()),
                VerificationStatus::NotApplicable,
            ));
        }
        if !request.missing_inputs.is_empty() {
            let mut p = AiPrediction::failure(
                request.task,
                model_id,
                &model_version,
                &weights_version,
                PredictionStatus::InvalidInput,
                format!("缺少输入条件：{}", request.missing_inputs.join("、")),
            );
            p.entity = part_level_entity(&request.entity, request.task);
            p.granularity = request.task.granularity();
            p.missing_inputs = request.missing_inputs.clone();
            p.parameters = request.parameters.clone();
            p.input_source = request.input_source.clone();
            p.applicable_process = Some(request.task.default_process().into());
            p.verification_status = VerificationStatus::MissingInput;
            return Ok(vec![p]);
        }
        if cancel.load(Ordering::SeqCst) {
            return Ok(fail(PredictionStatus::Cancelled, "推理已取消".into(), VerificationStatus::NotEvaluated));
        }
        let availability = self.registry.resolve(descriptor);
        if !availability.is_available() {
            return Ok(fail(
                PredictionStatus::Failed,
                format!("模型不可用：{}", availability_detail(&availability)),
                VerificationStatus::ModelUnavailable,
            ));
        }
        if let Err(error) = self.load_model(model_id) {
            return Ok(fail(
                PredictionStatus::Failed,
                format!("模型加载失败：{error:#}"),
                VerificationStatus::ModelUnavailable,
            ));
        }
        let (predictor, loaded_weights_version) = {
            let loaded = self.loaded.lock().unwrap();
            let entry = loaded.get(model_id).context("model disappeared after load")?;
            (entry.predictor.clone(), entry.weights_version.clone())
        };
        let key = self.cache_key(model_id, &loaded_weights_version, request);
        if let Some(cached) = self.cache.lock().unwrap().get(&key).cloned() {
            self.cache_hits.fetch_add(1, Ordering::SeqCst);
            // 缓存命中时刷新 LRU 顺序。
            let mut order = self.cache_order.lock().unwrap();
            if let Some(pos) = order.iter().position(|k| k == &key) {
                let k = order.remove(pos);
                order.push(k);
            }
            return Ok(cached);
        }
        self.cache_misses.fetch_add(1, Ordering::SeqCst);
        let started = std::time::Instant::now();
        let result = predictor.predict(request, cancel);
        let elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
        match result {
            Ok(mut predictions) => {
                for p in &mut predictions {
                    p.parameters = request.parameters.clone();
                    p.input_source = request.input_source.clone();
                    if p.task_id.is_empty() {
                        p.task_id = request.task.key().into();
                    }
                    if p.inference_ms == 0.0 {
                        p.inference_ms = elapsed_ms;
                    }
                }
                for p in &predictions {
                    p.validate().with_context(|| format!("predictor {model_id} returned invalid prediction"))?;
                }
                if cancel.load(Ordering::SeqCst) {
                    return Ok(fail(PredictionStatus::Cancelled, "推理已取消".into(), VerificationStatus::NotEvaluated));
                }
                self.store_cache(key, predictions.clone());
                Ok(predictions)
            }
            Err(error) if cancel.load(Ordering::SeqCst) => {
                Ok(fail(PredictionStatus::Cancelled, format!("推理已取消：{error:#}"), VerificationStatus::NotEvaluated))
            }
            Err(error) => Ok(fail(PredictionStatus::Failed, format!("推理失败：{error:#}"), VerificationStatus::InferenceFailed)),
        }
    }

    fn store_cache(&self, key: String, predictions: Vec<AiPrediction>) {
        let mut cache = self.cache.lock().unwrap();
        let mut order = self.cache_order.lock().unwrap();
        if !cache.contains_key(&key) {
            if cache.len() >= self.cache_capacity {
                if let Some(oldest) = order.first().cloned() {
                    order.remove(0);
                    cache.remove(&oldest);
                }
            }
            order.push(key.clone());
        }
        cache.insert(key, predictions);
    }
}

fn availability_detail(availability: &ModelAvailability) -> String {
    match availability {
        ModelAvailability::Available { .. } => "可用".into(),
        ModelAvailability::Unavailable { gap, detail } => format!("{gap:?}：{detail}"),
    }
}

/// 失败结果按任务粒度归一化：面级任务保留原实体要求，零件级任务清空面/特征引用。
fn part_level_entity(entity: &PredictionEntity, task: PredictionTask) -> PredictionEntity {
    match task.granularity() {
        crate::manufacturing::prediction::PredictionGranularity::Part => PredictionEntity {
            topology_id: None,
            feature_id: None,
            ..entity.clone()
        },
        _ => entity.clone(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manufacturing::prediction::{PredictionEntity, PredictionValue};
    use std::sync::atomic::AtomicUsize;

    struct MockPredictor {
        id: String,
        calls: Arc<AtomicUsize>,
        cancel_after: Option<usize>,
    }

    impl Predictor for MockPredictor {
        fn model_id(&self) -> &str {
            &self.id
        }
        fn weights_version(&self) -> &str {
            "mock-weights"
        }
        fn predict(&self, request: &InferenceRequest, cancel: &AtomicBool) -> Result<Vec<AiPrediction>> {
            let call = self.calls.fetch_add(1, Ordering::SeqCst);
            if self.cancel_after.is_some_and(|n| call >= n) || cancel.load(Ordering::SeqCst) {
                bail!("cancelled by test");
            }
            let mut p = AiPrediction {
                task: request.task,
                task_id: request.task.key().into(),
                model: self.id.clone(),
                model_version: "1".into(),
                weights_version: "mock-weights".into(),
                entity: request.entity.clone(),
                granularity: request.task.granularity(),
                value: PredictionValue::scalar(42.0, "min"),
                confidence: None,
                applicable_process: Some(request.task.default_process().into()),
                parameters: BTreeMap::new(),
                missing_inputs: vec![],
                inference_ms: 0.0,
                status: PredictionStatus::Succeeded,
                failure_reason: None,
                derived: false,
                provenance: "mock".into(),
                input_source: request.input_source.clone(),
                dfm_rule_id: None,
                evidence: vec![],
                verification_status: VerificationStatus::NotEvaluated,
            };
            if p.granularity == crate::manufacturing::prediction::PredictionGranularity::Part {
                p.entity.topology_id = None;
                p.entity.feature_id = None;
            }
            Ok(vec![p])
        }
    }

    fn runtime_with_mock(dir: &Path, calls: Arc<AtomicUsize>) -> InferenceRuntime {
        use crate::manufacturing::registry::{builtin_descriptors, ModelDescriptor};
        std::fs::create_dir_all(dir.join("mock")).unwrap();
        let weights = dir.join("mock/w.bin");
        std::fs::write(&weights, b"mock-weights").unwrap();
        let sha = crate::manufacturing::registry::file_sha1(&weights).unwrap();
        let mut registry = ModelRegistry::new(dir);
        let mut d: ModelDescriptor = builtin_descriptors()
            .into_iter()
            .find(|m| m.id == "virl-cnc-time")
            .unwrap();
        d.known_gap = None;
        d.weights = Some(crate::manufacturing::registry::WeightSpec {
            file: "mock/w.bin".into(),
            format: crate::manufacturing::registry::WeightFormat::Safetensors,
            size_bytes: Some(12),
            sha1: Some(sha),
            sha256: None,
        });
        registry.register(d.clone()).unwrap();
        let mut runtime = InferenceRuntime::new(registry);
        let id = d.id.clone();
        runtime.register_loader(
            id.clone(),
            Arc::new(move |_path: &Path, desc: &ModelDescriptor| {
                Ok(Arc::new(MockPredictor {
                    id: desc.id.clone(),
                    calls: calls.clone(),
                    cancel_after: None,
                }) as Arc<dyn Predictor>)
            }),
        );
        runtime
    }

    #[test]
    fn unavailable_model_returns_failure_without_loading() {
        let dir = std::env::temp_dir().join(format!("aag-ai-rt-unavail-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let registry = ModelRegistry::builtin(&dir);
        let runtime = InferenceRuntime::new(registry);
        let request = InferenceRequest::new(
            PredictionTask::BendCollision,
            PredictionEntity::for_geometry(1),
        );
        let result = runtime
            .run("bendfm-tool-collision", &request, &AtomicBool::new(false))
            .unwrap();
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].status, PredictionStatus::Failed);
        assert!(result[0].failure_reason.as_deref().unwrap().contains("不可用"));
        assert!(!runtime.is_loaded("bendfm-tool-collision"));
        assert_eq!(runtime.load_count(), 0);
    }

    #[test]
    fn load_on_demand_cache_and_release() {
        let dir = std::env::temp_dir().join(format!("aag-ai-rt-cache-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let calls = Arc::new(AtomicUsize::new(0));
        let runtime = runtime_with_mock(&dir, calls.clone());
        assert!(!runtime.is_loaded("virl-cnc-time"));
        let request = InferenceRequest::new(
            PredictionTask::CncMachiningTime,
            PredictionEntity::for_geometry(9).with_definition("def-9"),
        )
        .with_geometry("geo-v1")
        .with_context("ctx-a")
        .with_payload(serde_json::json!({"a": 1}), "fp-1");
        let first = runtime.run("virl-cnc-time", &request, &AtomicBool::new(false)).unwrap();
        assert_eq!(first[0].status, PredictionStatus::Succeeded);
        assert_eq!(first[0].unit(), Some("min"));
        assert_eq!(calls.load(Ordering::SeqCst), 1);
        assert!(runtime.is_loaded("virl-cnc-time"));

        let second = runtime.run("virl-cnc-time", &request, &AtomicBool::new(false)).unwrap();
        assert_eq!(second, first, "cached result identical");
        assert_eq!(calls.load(Ordering::SeqCst), 1, "cache hit avoids recompute");
        assert_eq!(runtime.cache_stats(), (1, 1));

        // 制造条件变化会失效缓存。
        let mut changed = request.clone();
        changed.context_signature = "ctx-b".into();
        runtime.run("virl-cnc-time", &changed, &AtomicBool::new(false)).unwrap();
        assert_eq!(calls.load(Ordering::SeqCst), 2);

        assert!(runtime.unload_model("virl-cnc-time"));
        assert!(!runtime.is_loaded("virl-cnc-time"));
        runtime.run("virl-cnc-time", &request, &AtomicBool::new(false)).unwrap();
        assert_eq!(calls.load(Ordering::SeqCst), 3);
        assert_eq!(runtime.load_count(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn cancellation_and_missing_inputs_never_return_values() {
        let dir = std::env::temp_dir().join(format!("aag-ai-rt-cancel-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let calls = Arc::new(AtomicUsize::new(0));
        let runtime = runtime_with_mock(&dir, calls.clone());
        let request = InferenceRequest::new(
            PredictionTask::CncMachiningTime,
            PredictionEntity::for_geometry(1),
        );
        let cancel = AtomicBool::new(true);
        let cancelled = runtime.run("virl-cnc-time", &request, &cancel).unwrap();
        assert_eq!(cancelled[0].status, PredictionStatus::Cancelled);
        assert!(cancelled[0].failure_reason.is_some());
        assert_eq!(calls.load(Ordering::SeqCst), 0);

        let missing = request.clone().with_missing("材料");
        let invalid = runtime.run("virl-cnc-time", &missing, &AtomicBool::new(false)).unwrap();
        assert_eq!(invalid[0].status, PredictionStatus::InvalidInput);
        assert_eq!(invalid[0].missing_inputs, vec!["材料".to_string()]);
        assert!(invalid[0].validate().is_ok());
        assert_eq!(calls.load(Ordering::SeqCst), 0);

        let wrong_task = InferenceRequest::new(
            PredictionTask::ResidualStress,
            PredictionEntity::for_geometry(1),
        );
        let wrong = runtime.run("virl-cnc-time", &wrong_task, &AtomicBool::new(false)).unwrap();
        assert_eq!(wrong[0].status, PredictionStatus::InvalidInput);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
