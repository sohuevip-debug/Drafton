//! 第三阶段：process-gnn Rust/Candle 推理与 Python 训练端逐张量一致性测试，
//! 以及注册表 → 运行时 → 预测器的端到端校验（仅使用已固定摘要的正式权重）。

use aag_rs::manufacturing::prediction::{
    PredictionEntity, PredictionStatus, PredictionTask, PredictionValue,
};
use aag_rs::manufacturing::process_gnn::{ProcessGnnModel, ProcessGraphInput};
use aag_rs::manufacturing::registry::ModelRegistry;
use aag_rs::manufacturing::runtime::{InferenceRequest, InferenceRuntime};
use aag_rs::manufacturing::builtin_runtime;
use std::path::PathBuf;

fn manifest_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn fixture_dir() -> PathBuf {
    manifest_dir().join("tests").join("fixtures").join("process_gnn")
}

fn read_json(path: &PathBuf) -> serde_json::Value {
    let text = std::fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("缺少夹具 {}: {e}（需先运行 train/process_gnn.py --fixture）", path.display()));
    serde_json::from_str(&text).expect("夹具 JSON 解析失败")
}

fn max_abs_diff(a: &[Vec<f32>], b: &[Vec<f32>]) -> f32 {
    assert_eq!(a.len(), b.len(), "行数不一致");
    let mut worst = 0f32;
    for (ra, rb) in a.iter().zip(b.iter()) {
        assert_eq!(ra.len(), rb.len(), "列数不一致");
        for (x, y) in ra.iter().zip(rb.iter()) {
            worst = worst.max((x - y).abs());
        }
    }
    worst
}

#[test]
fn rust_forward_matches_python_reference() {
    let fixture = fixture_dir();
    let model = ProcessGnnModel::load(&fixture.join("weights.safetensors"))
        .expect("加载夹具权重");
    let input_json = read_json(&fixture.join("parity_input.json"));
    let graph: ProcessGraphInput =
        serde_json::from_value(input_json).expect("解析 parity_input.json");
    graph.validate().expect("图输入校验");

    let expected = read_json(&fixture.join("parity_expected.json"));
    let expected_logits: Vec<Vec<f32>> = expected["logits"]
        .as_array()
        .expect("logits")
        .iter()
        .map(|row| {
            row.as_array()
                .expect("logit row")
                .iter()
                .map(|v| v.as_f64().expect("logit") as f32)
                .collect()
        })
        .collect();
    let expected_probs: Vec<Vec<f32>> = expected["probs"]
        .as_array()
        .expect("probs")
        .iter()
        .map(|row| {
            row.as_array()
                .expect("prob row")
                .iter()
                .map(|v| v.as_f64().expect("prob") as f32)
                .collect()
        })
        .collect();

    let logits = model.forward_logits(&graph, None).expect("Rust 前向");
    let probs = model.predict_probs(&graph, None).expect("Rust 概率");
    let logit_err = max_abs_diff(&logits, &expected_logits);
    let prob_err = max_abs_diff(&probs, &expected_probs);
    assert!(logit_err < 5e-4, "logits 最大误差 {logit_err}");
    assert!(prob_err < 5e-4, "probs 最大误差 {prob_err}");

    // 概率归一化与 argmax 一致
    let classes = aag_rs::manufacturing::process_gnn::class_keys();
    assert_eq!(classes.len(), 9);
    for (lp, rp) in logits.iter().zip(probs.iter()) {
        let sum: f32 = rp.iter().sum();
        assert!((sum - 1.0).abs() < 1e-4, "概率和 {sum}");
        let arg_logit = lp
            .iter()
            .enumerate()
            .max_by(|(ia, a), (ib, b)| a.total_cmp(b).then_with(|| ib.cmp(ia)))
            .map(|(i, _)| i)
            .unwrap();
        let arg_prob = rp
            .iter()
            .enumerate()
            .max_by(|(ia, a), (ib, b)| a.total_cmp(b).then_with(|| ib.cmp(ia)))
            .map(|(i, _)| i)
            .unwrap();
        assert_eq!(arg_logit, arg_prob);
    }
}

#[test]
fn runtime_runs_registered_process_gnn_end_to_end() {
    // 正式权重位于 assets/process_gnn/weights.safetensors，注册表按固定大小与 SHA-1 校验。
    let root = manifest_dir().join("assets");
    let runtime: InferenceRuntime = builtin_runtime(root);
    let availability = runtime.availability("process-gnn").expect("注册表条目");
    assert!(availability.is_available(), "process-gnn 权重应可用：{availability:?}");
    assert!(!runtime.is_loaded("process-gnn"), "启动后不得预加载模型");

    let fixture = fixture_dir();
    let input_json = read_json(&fixture.join("parity_input.json"));
    let expected = read_json(&fixture.join("parity_expected.json"));
    let expected_probs: Vec<Vec<f32>> = expected["probs"]
        .as_array()
        .expect("probs")
        .iter()
        .map(|row| {
            row.as_array()
                .expect("prob row")
                .iter()
                .map(|v| v.as_f64().expect("prob") as f32)
                .collect()
        })
        .collect();
    let face_count = input_json["face_ids"].as_array().expect("face_ids").len();

    let request = InferenceRequest::new(
        PredictionTask::ManufacturingProcess,
        PredictionEntity::for_geometry(1).with_definition("part-def-1"),
    )
    .with_geometry("parity-geometry")
    .with_context("process=cnc")
    .with_payload(input_json.clone(), "parity-input");

    let cancel = InferenceRuntime::new_cancel_token();
    let first = runtime.run("process-gnn", &request, &cancel).expect("推理");
    assert_eq!(first.len(), face_count, "每个面一个预测");
    assert!(runtime.is_loaded("process-gnn"), "运行后应按需加载");
    assert_eq!(runtime.cache_stats(), (0, 1), "首次为缓存未命中");
    for (i, p) in first.iter().enumerate() {
        assert_eq!(p.status, PredictionStatus::Succeeded);
        assert_eq!(p.task, PredictionTask::ManufacturingProcess);
        assert_eq!(p.entity.topology_id, Some(i as u64));
        assert!(p.confidence.is_none(), "未校准模型不得填置信度");
        let PredictionValue::Probabilities { classes, probs } = &p.value else {
            panic!("面级结果应为概率分布");
        };
        assert_eq!(classes.len(), 9);
        let err = probs
            .iter()
            .zip(expected_probs[i].iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0f32, f32::max);
        assert!(err < 5e-4, "面 {i} 概率误差 {err}");
    }

    // 相同请求命中缓存：不重复推理、不重复加载。
    let second = runtime.run("process-gnn", &request, &cancel).expect("缓存命中");
    assert_eq!(second.len(), face_count);
    assert_eq!(runtime.cache_stats(), (1, 1));
    assert_eq!(runtime.load_count(), 1);
}

#[test]
fn isolated_models_never_produce_values() {
    let runtime: InferenceRuntime = builtin_runtime(manifest_dir().join("assets"));
    let cancel = InferenceRuntime::new_cancel_token();
    for (model, task) in [
        ("virl-cnc-time", PredictionTask::CncMachiningTime),
        ("bendfm-feasibility", PredictionTask::BendFeasibility),
    ] {
        assert!(!runtime.availability(model).unwrap().is_available());
        let request = InferenceRequest::new(task, PredictionEntity::for_geometry(1));
        let out = runtime.run(model, &request, &cancel).expect("隔离模型返回失败结果");
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].status, PredictionStatus::Failed);
        assert!(out[0].failure_reason.as_deref().is_some_and(|r| !r.is_empty()));
        assert!(!runtime.is_loaded(model), "隔离模型不得加载");
    }
    // 注册表内置条目完整
    let registry = ModelRegistry::builtin(manifest_dir().join("assets"));
    assert_eq!(registry.list().len(), 8);
}
