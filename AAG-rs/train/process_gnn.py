#!/usr/bin/env python3
"""Offline training for the AAG-rs face-level manufacturing-process GNN.

The upstream repository only ships a synthetic dataset generator (no network,
no weights). This script reads the generated `data/Graph/*.json` +
`data/Label/*.xlsx`, trains the compact edge-conditioned GraphSAGE model that
`AAG-rs/src/manufacturing/process_gnn.rs` implements, and exports:

  - `weights.safetensors` (single file, includes standardization stats)
  - `metrics.json` (split sizes, accuracy, per-class precision/recall/F1,
    confusion matrix)
  - a parity fixture (one test graph + Python logits/probabilities) used by the
    Rust test `tests/process_gnn_parity.rs`.

Python is used for offline training only; production inference is Rust/Candle.
"""
import argparse
import json
import math
import os
import random
import shutil
from pathlib import Path

import openpyxl
import torch
import torch.nn as nn
from safetensors.torch import save_file

FACE_DIM = 10
EDGE_DIM = 16
CLASSES = 9  # upstream label ids 1..9
CLASS_KEYS = [
    "rough_turning", "rough_milling", "drilling", "finish_turning", "finish_milling",
    "drilling_reaming", "turning_grinding", "milling_grinding", "drilling_grinding",
]
HIDDEN = 64
LAYERS = 2


class Block(nn.Module):
    def __init__(self, hidden: int):
        super().__init__()
        self.msg = nn.Linear(hidden * 3, hidden)
        self.upd = nn.Linear(hidden * 2, hidden)
        self.norm = nn.LayerNorm(hidden)
        self.drop = nn.Dropout(0.15)

    def forward(self, h, he, src, dst):
        n = h.shape[0]
        msg = self.drop(self.msg(torch.cat([h[src], h[dst], he], dim=1)).relu())
        pooled = torch.zeros_like(h).index_add_(0, dst, msg) if msg.numel() else torch.zeros_like(h)
        deg = torch.zeros(n, dtype=h.dtype, device=h.device).index_add_(
            0, dst, torch.ones_like(dst, dtype=h.dtype)
        )
        pooled = pooled / deg.clamp(min=1.0).unsqueeze(1)
        upd = self.drop(self.upd(torch.cat([h, pooled], dim=1)).relu())
        return self.norm(h + upd)


class ProcessGnn(nn.Module):
    def __init__(self, hidden: int = HIDDEN, classes: int = CLASSES):
        super().__init__()
        self.node_in = nn.Linear(FACE_DIM, hidden)
        self.node_norm_in = nn.LayerNorm(hidden)
        self.edge_in = nn.Linear(EDGE_DIM, hidden)
        self.edge_norm_in = nn.LayerNorm(hidden)
        self.layers = nn.ModuleList([Block(hidden) for _ in range(LAYERS)])
        self.drop_in = nn.Dropout(0.1)
        self.head = nn.Sequential(nn.Linear(hidden, hidden), nn.ReLU(), nn.Linear(hidden, classes))

    def forward(self, x, e, src, dst):
        h = self.drop_in(self.node_norm_in(self.node_in(x)))
        he = self.edge_norm_in(self.edge_in(e)) if e.numel() else e.new_zeros((0, h.shape[1]))
        for layer in self.layers:
            h = layer(h, he, src, dst)
        return self.head(h)


def load_sample(graph_path: Path, label_path: Path):
    graph = json.loads(graph_path.read_text(encoding="utf-8"))
    face_attr = graph["Geom Face Attributes"]
    edge_attr = graph["Geom Edge Attributes"]
    src, dst = graph["Geom Face Adj. Matrix"]
    wb = openpyxl.load_workbook(label_path, read_only=True)
    ws = wb.active
    labels = []
    for row in ws.iter_rows(min_row=2, values_only=True):
        if row is None or row[1] is None:
            continue
        labels.append(int(row[1]))
    wb.close()
    if len(labels) != len(face_attr):
        raise ValueError(f"{graph_path.name}: label count {len(labels)} != faces {len(face_attr)}")
    if len(src) != len(dst) or len(src) != len(edge_attr):
        raise ValueError(f"{graph_path.name}: edge adjacency/attr mismatch")
    if any(len(r) != FACE_DIM for r in face_attr) or any(len(r) != EDGE_DIM for r in edge_attr):
        raise ValueError(f"{graph_path.name}: unexpected feature dims")
    if not labels or min(labels) < 1 or max(labels) > CLASSES:
        raise ValueError(f"{graph_path.name}: labels outside 1..{CLASSES}")
    return {
        "id": graph_path.stem,
        "x": torch.tensor(face_attr, dtype=torch.float32),
        "e": torch.tensor(edge_attr, dtype=torch.float32),
        "src": torch.tensor(src, dtype=torch.long),
        "dst": torch.tensor(dst, dtype=torch.long),
        "y": torch.tensor([v - 1 for v in labels], dtype=torch.long),
    }


def compute_stats(samples):
    xs = torch.cat([s["x"] for s in samples], dim=0)
    es = torch.cat([s["e"] for s in samples], dim=0)
    node_mean = xs.mean(0)
    node_std = xs.std(0, unbiased=False).clamp(min=1e-6)
    edge_mean = es.mean(0)
    edge_std = es.std(0, unbiased=False).clamp(min=1e-6)
    return node_mean, node_std, edge_mean, edge_std


def standardize(samples, node_mean, node_std, edge_mean, edge_std):
    for s in samples:
        s["x"] = (s["x"] - node_mean) / node_std
        s["e"] = (s["e"] - edge_mean) / edge_std
    return samples


def collate(batch):
    xs, es, srcs, dsts, ys = [], [], [], [], []
    node_off = 0
    edge_off = 0
    for s in batch:
        xs.append(s["x"])
        es.append(s["e"])
        srcs.append(s["src"] + node_off)
        dsts.append(s["dst"] + node_off)
        ys.append(s["y"])
        node_off += s["x"].shape[0]
        edge_off += s["e"].shape[0]
    return (
        torch.cat(xs, 0),
        torch.cat(es, 0) if es else torch.zeros((0, EDGE_DIM)),
        torch.cat(srcs, 0) if srcs else torch.zeros((0,), dtype=torch.long),
        torch.cat(dsts, 0) if dsts else torch.zeros((0,), dtype=torch.long),
        torch.cat(ys, 0),
    )


def predict_all(model, samples):
    model.eval()
    preds = []
    with torch.no_grad():
        for s in samples:
            logits = model(s["x"], s["e"], s["src"], s["dst"])
            preds.append(logits)
    return preds


def evaluate(model, samples):
    preds = predict_all(model, samples)
    y_true = torch.cat([s["y"] for s in samples]) if samples else torch.zeros((0,), dtype=torch.long)
    y_pred = torch.cat([p.argmax(1) for p in preds]) if preds else torch.zeros((0,), dtype=torch.long)
    conf = [[0] * CLASSES for _ in range(CLASSES)]
    for t, p in zip(y_true.tolist(), y_pred.tolist()):
        conf[t][p] += 1
    per_class = []
    for c in range(CLASSES):
        tp = conf[c][c]
        fp = sum(conf[r][c] for r in range(CLASSES)) - tp
        fn = sum(conf[c]) - tp
        precision = tp / (tp + fp) if tp + fp else None
        recall = tp / (tp + fn) if tp + fn else None
        f1 = (2 * tp / (2 * tp + fp + fn)) if (2 * tp + fp + fn) else None
        per_class.append({
            "class_id": c + 1, "key": CLASS_KEYS[c],
            "support": sum(conf[c]), "precision": precision, "recall": recall, "f1": f1,
        })
    total = len(y_true)
    correct = sum(conf[c][c] for c in range(CLASSES))
    macro_f1 = sum(c["f1"] for c in per_class if c["f1"] is not None) / max(
        1, sum(1 for c in per_class if c["f1"] is not None)
    )
    return {
        "faces": total,
        "accuracy": correct / total if total else None,
        "macro_f1": macro_f1 if total else None,
        "per_class": per_class,
        "confusion_matrix": conf,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", required=True, help="generator data/ directory")
    parser.add_argument("--out", required=True, help="output model directory")
    parser.add_argument("--epochs", type=int, default=160)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--lr", type=float, default=3e-3)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--fixture", default="", help="optional parity fixture output directory")
    parser.add_argument("--limit", type=int, default=0)
    args = parser.parse_args()

    random.seed(args.seed)
    torch.manual_seed(args.seed)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    data = Path(args.data)

    graph_dir, label_dir = data / "Graph", data / "Label"
    ids = []
    for p in sorted(graph_dir.glob("*.json"), key=lambda p: (int(p.stem) if p.stem.isdigit() else 10**9, p.stem)):
        if (label_dir / f"{p.stem}.xlsx").exists():
            ids.append(p.stem)
    if args.limit:
        ids = ids[: args.limit]
    if len(ids) < 10:
        raise SystemExit(f"not enough labeled samples: {len(ids)}")
    samples = []
    skipped = []
    for sid in ids:
        try:
            samples.append(load_sample(graph_dir / f"{sid}.json", label_dir / f"{sid}.xlsx"))
        except Exception as error:  # keep generation anomalies explicit
            skipped.append({"id": sid, "error": str(error)})
    if len(samples) < 10:
        raise SystemExit(f"not enough valid samples after filtering: {len(samples)} (skipped {len(skipped)})")
    random.Random(args.seed).shuffle(samples)
    n = len(samples)
    n_test = max(2, int(round(n * 0.15)))
    n_val = max(2, int(round(n * 0.15)))
    test, val, train = samples[:n_test], samples[n_test:n_test + n_val], samples[n_test + n_val:]

    node_mean, node_std, edge_mean, edge_std = compute_stats(train)
    for split in (train, val, test):
        standardize(split, node_mean, node_std, edge_mean, edge_std)

    model = ProcessGnn()
    opt = torch.optim.Adam(model.parameters(), lr=args.lr, weight_decay=1e-3)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs)
    counts = torch.zeros(CLASSES)
    for s in train:
        for v in s["y"].tolist():
            counts[v] += 1
    weights = (counts.sum() / (counts.clamp(min=1.0) * CLASSES)).clamp(max=10.0)
    loss_fn = nn.CrossEntropyLoss(weight=weights, label_smoothing=0.05)

    best_state, best_val = None, -1.0
    history = []
    for epoch in range(args.epochs):
        model.train()
        order = list(range(len(train)))
        random.Random(args.seed + epoch).shuffle(order)
        total_loss = 0.0
        batches = 0
        for start in range(0, len(order), args.batch):
            batch = [train[i] for i in order[start:start + args.batch]]
            x, e, src, dst, y = collate(batch)
            opt.zero_grad()
            logits = model(x, e, src, dst)
            loss = loss_fn(logits, y)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 5.0)
            opt.step()
            total_loss += float(loss.detach())
            batches += 1
        scheduler.step()
        val_metrics = evaluate(model, val)
        val_acc = val_metrics["accuracy"] or 0.0
        history.append({"epoch": epoch + 1, "loss": total_loss / max(1, batches), "val_accuracy": val_acc})
        if val_acc > best_val:
            best_val = val_acc
            best_state = {k: v.detach().clone() for k, v in model.state_dict().items()}
        if (epoch + 1) % 20 == 0 or epoch == args.epochs - 1:
            print(f"epoch {epoch + 1:3d} loss={total_loss / max(1, batches):.4f} val_acc={val_acc:.4f}")
    if best_state is not None:
        model.load_state_dict(best_state)

    train_eval = evaluate(model, train)
    val_eval = evaluate(model, val)
    test_eval = evaluate(model, test)

    # PyTorch Sequential(Linear, ReLU, Linear) 的第二个 Linear 位于索引 2；
    # 导出的 safetensors 统一重命名为 head.0 / head.1，与 Rust 端张量清单一致。
    export = {}
    for k, v in model.state_dict().items():
        key = "head.1." + k[len("head.2."):] if k.startswith("head.2.") else k
        export[key] = v.detach().float().contiguous().cpu()
    export["stats.node_mean"] = node_mean.float().contiguous()
    export["stats.node_std"] = node_std.float().contiguous()
    export["stats.edge_mean"] = edge_mean.float().contiguous()
    export["stats.edge_std"] = edge_std.float().contiguous()
    save_file(export, str(out / "weights.safetensors"))

    metrics = {
        "protocol": "process-gnn-rust-v1",
        "source_dataset": "synthetic generator from mah95/Deep-Transfer-Learning-with-Graph-Neural-Networks-for-the-Selection-of-Manufacturing-Processes (Apache-2.0)",
        "dataset_note": "Newly generated with the upstream generator via an OCP compatibility shim; NOT the original paper dataset or original weights.",
        "hidden": HIDDEN, "layers": LAYERS, "classes": CLASS_KEYS,
        "epochs": args.epochs, "seed": args.seed, "batch": args.batch, "lr": args.lr,
        "samples_total": n, "samples_skipped": skipped,
        "split": {"train": len(train), "val": len(val), "test": len(test)},
        "train": train_eval, "val": val_eval, "test": test_eval,
        "history_tail": history[-5:],
    }
    (out / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")

    if args.fixture:
        fx = Path(args.fixture)
        fx.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(out / "weights.safetensors", fx / "weights.safetensors")
        sample = test[0].copy()
        sample["x"] = (sample["x"] * node_std + node_mean)
        sample["e"] = (sample["e"] * edge_std + edge_mean)
        model.eval()
        with torch.no_grad():
            logits = model(
                (sample["x"] - node_mean) / node_std,
                (sample["e"] - edge_mean) / edge_std,
                sample["src"], sample["dst"],
            )
            probs = torch.softmax(logits, dim=1)
        fixture_input = {
            "face_ids": list(range(sample["x"].shape[0])),
            "face_attr": sample["x"].tolist(),
            "edge_src": sample["src"].tolist(),
            "edge_dst": sample["dst"].tolist(),
            "edge_attr": sample["e"].tolist(),
        }
        (fx / "parity_input.json").write_text(json.dumps(fixture_input), encoding="utf-8")
        (fx / "parity_expected.json").write_text(json.dumps({
            "source_id": test[0]["id"],
            "logits": logits.tolist(),
            "probs": probs.tolist(),
        }), encoding="utf-8")
        print("parity fixture written to", fx)

    print(json.dumps({"test_accuracy": test_eval["accuracy"], "test_macro_f1": test_eval["macro_f1"],
                      "split": metrics["split"], "skipped": len(skipped)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
