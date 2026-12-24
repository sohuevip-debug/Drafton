#!/usr/bin/env python3
"""TASK-26/29: reproduce Process-GNN baseline and measure softmax calibration.

Reads the frozen synthetic test split and the installed safetensors weights,
computes accuracy / macro-F1 / ECE / Brier score, fits temperature scaling on
the validation split, and reports calibrated metrics. Offline analysis only;
it never modifies weights or test labels.
"""
import argparse
import json
import math
import random
from pathlib import Path

import numpy as np
import torch
from safetensors.torch import load_file

import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from process_gnn import ProcessGnn, load_sample  # noqa: E402


def split_samples(data: Path, seed: int = 42):
    graph_dir, label_dir = data / "Graph", data / "Label"
    ids = [
        p.stem for p in sorted(graph_dir.glob("*.json"), key=lambda p: (int(p.stem) if p.stem.isdigit() else 10**9, p.stem))
        if (label_dir / f"{p.stem}.xlsx").exists()
    ]
    samples = []
    for sid in ids:
        try:
            samples.append(load_sample(graph_dir / f"{sid}.json", label_dir / f"{sid}.xlsx"))
        except Exception:
            pass
    random.Random(seed).shuffle(samples)
    n = len(samples)
    n_test = max(2, int(round(n * 0.15)))
    n_val = max(2, int(round(n * 0.15)))
    return samples[:n_test], samples[n_test:n_test + n_val], samples[n_test + n_val:]


def predict_logits(model, samples, stats):
    model.eval()
    node_mean, node_std, edge_mean, edge_std = stats
    out = []
    with torch.no_grad():
        for s in samples:
            x = (s["x"] - node_mean) / node_std
            e = (s["e"] - edge_mean) / edge_std
            src, dst = s["src"], s["dst"]
            out.append(model(x, e, src, dst))
    return torch.cat(out, dim=0)


def metrics_from_logits(logits, samples, temperature: float = 1.0, bins: int = 10):
    probs = torch.softmax(logits / temperature, dim=-1).numpy()
    labels = np.concatenate([np.asarray(s["y"], dtype=np.int64) for s in samples])
    pred = probs.argmax(axis=1)
    acc = float((pred == labels).mean())
    f1s = []
    for c in range(probs.shape[1]):
        tp = int(((pred == c) & (labels == c)).sum())
        fp = int(((pred == c) & (labels != c)).sum())
        fn = int(((pred != c) & (labels == c)).sum())
        denom = 2 * tp + fp + fn
        f1s.append(0.0 if denom == 0 else 2 * tp / denom)
    macro_f1 = float(np.mean(f1s))
    confidence = probs.max(axis=1)
    correct = (pred == labels).astype(float)
    ece = 0.0
    for b in range(bins):
        lo, hi = b / bins, (b + 1) / bins
        mask = (confidence >= lo) & (confidence < hi if b < bins - 1 else confidence <= hi)
        if mask.any():
            ece += mask.mean() * abs(confidence[mask].mean() - correct[mask].mean())
    brier = float(np.mean((probs[np.arange(len(labels)), labels] - 1.0) ** 2 + (1 - probs[np.arange(len(labels)), labels]) ** 2))
    return {
        "accuracy": acc, "macro_f1": macro_f1, "ece": float(ece), "brier": brier,
        "mean_max_prob": float(confidence.mean()), "mean_true_prob": float(probs[np.arange(len(labels)), labels].mean()),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", required=True)
    parser.add_argument("--weights", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    test, val, _train = split_samples(Path(args.data))
    w = load_file(args.weights)
    stats = (w["stats.node_mean"], w["stats.node_std"], w["stats.edge_mean"], w["stats.edge_std"])
    model = ProcessGnn()
    state = {}
    for k, v in w.items():
        if k.startswith("stats."):
            continue
        # safetensors 导出时将 Python head.2 重命名为 head.1 以匹配 Rust 清单
        state["head.2." + k[len("head.1."):] if k.startswith("head.1.") else k] = v
    model.load_state_dict(state)
    val_logits = predict_logits(model, val, stats)
    test_logits = predict_logits(model, test, stats)
    before = metrics_from_logits(test_logits, test)
    best_t, best_ece = 1.0, float("inf")
    for t in np.linspace(0.2, 5.0, 97):
        ece = metrics_from_logits(val_logits, val, temperature=float(t))["ece"]
        if ece < best_ece:
            best_t, best_ece = float(t), ece
    after = metrics_from_logits(test_logits, test, temperature=best_t)
    report = {
        "schema": "drafton.ai.calibration.v1",
        "weights": str(args.weights),
        "test_parts": len(test),
        "val_parts": len(val),
        "uncalibrated": before,
        "fitted_temperature": best_t,
        "val_ece_at_temperature": best_ece,
        "calibrated": after,
        "note": "温度缩放仅在验证集拟合，测试集仅用于报告；生产推理器未改动，confidence 仍保持 None。",
    }
    Path(args.out).write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
