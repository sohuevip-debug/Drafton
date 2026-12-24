//! TASK-53：制造 AI 运行时异常与边界回归。
//! 所有失败/未评估断言均要求 PredictionValue::Unavailable、Probability=null，
//! 禁止 NaN、0 或固定概率冒充预测。
use aag_rs::manufacturing::{
    process_from_dfm, route, AiPrediction, InferenceRequest, InferenceRuntime, ModelDescriptor,
    ModelRegistry, PredictionEntity, PredictionStatus, PredictionTask, PredictionValue,
    RouterProcess, VerificationStatus,
};
use std::sync::atomic::AtomicBool;

struct TestDir(std::path::PathBuf);

impl TestDir {
    fn new(tag: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("aag-ai-boundary-{}-{}-{}", std::process::id(), tag, std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }
    fn path(&self) -> &std::path::Path {
        &self.0
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn isolated_runtime(tag: &str) -> (TestDir, InferenceRuntime) {
    let dir = TestDir::new(tag);
    let mut registry = ModelRegistry::new(dir.path());
    let mut descriptor = ModelRegistry::builtin(dir.path())
        .get("process-gnn")
        .unwrap()
        .clone();
    descriptor.known_gap = None;
    descriptor.weights = None;
    registry.register(descriptor).unwrap();
    let runtime = InferenceRuntime::new(registry);
    (dir, runtime)
}

fn request() -> InferenceRequest {
    InferenceRequest::new(PredictionTask::ManufacturingProcess, PredictionEntity::for_geometry(1))
        .with_geometry("geom-v1")
        .with_context("ctx-v1")
        .with_input_source("cad_ir_brep_payload")
}

#[test]
fn missing_weights_return_unavailable_verification_and_null_prediction() {
    let (_dir, runtime) = isolated_runtime("generic");
    let cancel = AtomicBool::new(false);
    let out = runtime.run("process-gnn", &request(), &cancel).unwrap();
    assert_eq!(out.len(), 1);
    let p = &out[0];
    assert_eq!(p.status, PredictionStatus::Failed);
    assert_eq!(p.verification_status, VerificationStatus::ModelUnavailable);
    assert_eq!(p.value, PredictionValue::Unavailable);
    assert!(p.validate().is_ok());
    assert!(p.unified_record()["PredictionValue"].is_null());
    assert!(p.unified_record()["Probability"].is_null());
}

#[test]
fn missing_manufacturing_parameters_are_reported_as_missing_input() {
    let (_dir, runtime) = isolated_runtime("generic");
    let cancel = AtomicBool::new(false);
    let req = request().with_missing("material");
    let out = runtime.run("process-gnn", &req, &cancel).unwrap();
    assert_eq!(out[0].status, PredictionStatus::InvalidInput);
    assert_eq!(out[0].verification_status, VerificationStatus::MissingInput);
    assert_eq!(out[0].missing_inputs, vec!["material".to_string()]);
    assert_eq!(out[0].value, PredictionValue::Unavailable);
}

#[test]
fn cancelled_inference_never_fabricates_prediction() {
    let (_dir, runtime) = isolated_runtime("generic");
    let cancel = AtomicBool::new(true);
    let out = runtime.run("process-gnn", &request(), &cancel).unwrap();
    assert_eq!(out[0].status, PredictionStatus::Cancelled);
    assert_eq!(out[0].verification_status, VerificationStatus::NotEvaluated);
    assert_eq!(out[0].value, PredictionValue::Unavailable);
}

#[test]
fn corrupted_weight_integrity_is_detected_before_loading() {
    let dir = TestDir::new("corrupt");
    let path = dir.path().join("process_gnn").join("weights.safetensors");
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    std::fs::write(&path, b"corrupt").unwrap();
    let mut registry = ModelRegistry::new(dir.path());
    let mut descriptor = ModelRegistry::builtin(dir.path())
        .get("process-gnn")
        .unwrap()
        .clone();
    descriptor.known_gap = None;
    descriptor.weights.as_mut().unwrap().sha256 =
        Some("0".repeat(64));
    registry.register(descriptor).unwrap();
    let availability = registry.availability("process-gnn").unwrap();
    assert!(!availability.is_available(), "SHA-256 mismatch must block loading");
    let runtime = InferenceRuntime::new(registry);
    let out = runtime.run("process-gnn", &request(), &AtomicBool::new(false)).unwrap();
    assert_eq!(out[0].verification_status, VerificationStatus::ModelUnavailable);
    assert_eq!(out[0].value, PredictionValue::Unavailable);
}

#[test]
fn router_never_falls_back_to_process_gnn_for_non_cnc_processes() {
    let (_dir, runtime) = isolated_runtime("generic");
    for process in [
        "sheet_metal", "injection_molding", "additive_manufacturing", "investment_casting",
    ] {
        let decision = route(
            &runtime,
            PredictionTask::ManufacturingProcess,
            RouterProcess::from_id(process),
            true, true, true, true, true,
        );
        assert!(!decision.is_ready(), "{process} must not route to process-gnn");
        assert_eq!(decision.model_id, None, "{process} must not fall back");
    }
    assert_eq!(process_from_dfm("sheet_metal"), RouterProcess::SheetMetal);
}

#[test]
fn failed_prediction_validate_rejects_fabricated_value() {
    let mut p = AiPrediction::failure(
        PredictionTask::BendCollision,
        "bendfm",
        "0.1",
        "none",
        PredictionStatus::Failed,
        "weights missing",
    );
    assert!(p.validate().is_ok());
    p.value = PredictionValue::scalar(0.0, "bool");
    assert!(p.validate().is_err(), "0 must not be used as unevaluated value");
    p.value = PredictionValue::scalar(f32::NAN, "");
    assert!(p.validate().is_err(), "NaN must not be used as unevaluated value");
}
