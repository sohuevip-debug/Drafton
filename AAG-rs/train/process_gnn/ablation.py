#!/usr/bin/env python3
"""Reproducible input ablation, encoder comparison and uncertainty study.

Runs on the same fixed split (seed=42, 15% val / 15% test) as
`train/process_gnn.py` so every number is directly comparable to the shipped
Process-GNN baseline. Production weights and Rust inference are NOT modified.

Scope:
  - TASK-28: semantic input ablation (face surface/normal vs position/area,
    edge vexity vs full edge geometry, graph topology).
  - TASK-29: encoder comparison (edge-conditioned GraphSAGE baseline,
    edge-conditioned GAT, AAGNet-like gated residual encoder, UV-Net-like
    local patch encoder).
  - TASK-30: temperature calibration, confidence-threshold rejection and
    out-of-distribution detection on standardised node features.
  - TASK-31: full classification metrics including precision/recall,
    macro/weighted F1, confusion matrix, per-class accuracy, ECE and latency.

Limitations are recorded explicitly: the dataset is the upstream synthetic
generator output, NOT real industrial operation labels. No accuracy target
(75% / 65%) is claimed from these experiments.
"""
import argparse
import json
import math
import random
import sys
import time
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from process_gnn import (  # noqa: E402
    CLASS_KEYS, CLASSES, EDGE_DIM, FACE_DIM, HIDDEN, LAYERS,
    Block, ProcessGnn, collate, compute_stats, evaluate,
    load_sample, standardize,
)

# Semantic feature groups recovered from the upstream generator:
# Face_Attr.py: [surface_type, center_in_part, cx, cy, cz, nx, ny, nz, uv_ratio, area]
# Edge_Attr.py: [vexity, curve_type, closed, mx, my, mz, tx, ty, tz,
#                x1, y1, z1, x2, y2, z2, length]
FACE_GROUPS = {
    "surface_and_normal": [0, 1, 5, 6, 7],
    "position_and_area": [2, 3, 4, 8, 9],
    "surface_type": [0],
    "normal": [5, 6, 7],
    "area": [9],
}
EDGE_GROUPS = {
    "vexity": [0],
    "curve_and_vexity": [0, 1, 2],
    "geometry": list(range(3, EDGE_DIM)),
}


class AttnBlock(nn.Module):
    """Edge-conditioned multi-head graph attention (TASK-29)."""

    def __init__(self, hidden: int, heads: int = 4):
        super().__init__()
        assert hidden % heads == 0
        self.heads = heads
        self.dim = hidden // heads
        self.q = nn.Linear(hidden, hidden)
        self.k = nn.Linear(hidden, hidden)
        self.v = nn.Linear(hidden, hidden)
        self.edge_score = nn.Linear(EDGE_DIM, heads)
        self.edge_value = nn.Linear(EDGE_DIM, hidden)
        self.out = nn.Linear(hidden, hidden)
        self.norm = nn.LayerNorm(hidden)
        self.drop = nn.Dropout(0.15)

    def forward(self, h, he, src, dst):
        n = h.shape[0]
        if src.numel() == 0:
            return h
        q = self.q(h).view(n, self.heads, self.dim)[dst]
        k = self.k(h).view(n, self.heads, self.dim)[src]
        v = self.v(h).view(n, self.heads, self.dim)[src]
        score = (q * k).sum(dim=2) / math.sqrt(self.dim)
        score = score + self.edge_score(he)
        alpha = torch.softmax(score, dim=0)
        ev = self.edge_value(he).view(-1, self.heads, self.dim)
        msg = (alpha.unsqueeze(2) * (v + ev)).reshape(-1, h.shape[1])
        pooled = torch.zeros_like(h).index_add_(0, dst, msg)
        deg = torch.zeros(n, dtype=h.dtype, device=h.device).index_add_(
            0, dst, torch.ones_like(dst, dtype=h.dtype)
        )
        pooled = pooled / deg.clamp(min=1.0).unsqueeze(1)
        return self.norm(h + self.drop(self.out(pooled).relu()))


class GatEncoder(nn.Module):
    def __init__(self, hidden: int = HIDDEN, layers: int = LAYERS):
        super().__init__()
        self.node_in = nn.Sequential(nn.Linear(FACE_DIM, hidden), nn.LayerNorm(hidden))
        self.layers = nn.ModuleList([AttnBlock(hidden) for _ in range(layers)])
        self.head = nn.Sequential(nn.Linear(hidden, hidden), nn.ReLU(), nn.Linear(hidden, CLASSES))

    def forward(self, x, e, src, dst):
        h = self.node_in(x)
        for layer in self.layers:
            h = layer(h, e, src, dst)
        return self.head(h)


class GatedResidualBlock(nn.Module):
    """AAGNet-like gated edge-conditioned message passing (TASK-29)."""

    def __init__(self, hidden: int, edge_dim: int):
        super().__init__()
        self.gate = nn.Linear(hidden * 2 + edge_dim, hidden)
        self.msg = nn.Linear(hidden * 2 + edge_dim, hidden)
        self.upd = nn.Linear(hidden * 2, hidden)
        self.norm = nn.LayerNorm(hidden)
        self.drop = nn.Dropout(0.15)

    def forward(self, h, he, src, dst):
        n = h.shape[0]
        pair = torch.cat([h[src], h[dst], he], dim=1) if he.numel() else torch.cat([h[src], h[dst]], dim=1)
        if not he.numel():
            pair = torch.cat([pair, h.new_zeros((pair.shape[0], 0))], dim=1)
        gate = torch.sigmoid(self.gate(pair))
        msg = (gate * self.msg(pair).relu())
        pooled = torch.zeros_like(h).index_add_(0, dst, msg) if msg.numel() else torch.zeros_like(h)
        deg = torch.zeros(n, dtype=h.dtype, device=h.device).index_add_(
            0, dst, torch.ones_like(dst, dtype=h.dtype)
        )
        pooled = pooled / deg.clamp(min=1.0).unsqueeze(1)
        upd = self.drop(self.upd(torch.cat([h, pooled], dim=1)).relu())
        return self.norm(h + upd)


class GatedEncoder(nn.Module):
    def __init__(self, hidden: int = HIDDEN, layers: int = LAYERS, edge_dim: int = EDGE_DIM):
        super().__init__()
        self.node_in = nn.Sequential(nn.Linear(FACE_DIM, hidden), nn.LayerNorm(hidden))
        self.edge_in = nn.Linear(edge_dim, hidden)
        self.layers = nn.ModuleList([GatedResidualBlock(hidden, hidden) for _ in range(layers)])
        self.head = nn.Sequential(nn.Linear(hidden, hidden), nn.ReLU(), nn.Linear(hidden, CLASSES))

    def forward(self, x, e, src, dst):
        h = self.node_in(x)
        he = self.edge_in(e) if e.numel() else e.new_zeros((0, h.shape[1]))
        for layer in self.layers:
            h = layer(h, he, src, dst)
        return self.head(h)


class LocalPatchEncoder(nn.Module):
    """UV-Net-like local patch MLP + neighbourhood pooling (TASK-29)."""

    def __init__(self, hidden: int = HIDDEN, layers: int = LAYERS):
        super().__init__()
        self.patch = nn.Sequential(
            nn.Linear(FACE_DIM + EDGE_DIM, hidden), nn.LayerNorm(hidden), nn.ReLU(),
            nn.Linear(hidden, hidden), nn.LayerNorm(hidden),
        )
        self.edge_in = nn.Linear(EDGE_DIM, hidden)
        self.layers = nn.ModuleList([Block(hidden) for _ in range(layers)])
        self.head = nn.Sequential(nn.Linear(hidden, hidden), nn.ReLU(), nn.Linear(hidden, CLASSES))

    def forward(self, x, e, src, dst):
        n = x.shape[0]
        # Edge attributes are incident-face features averaged per face before
        # the local patch MLP; this mirrors UV-Net's per-patch local encoding
        # without fabricating UV grids that the upstream dataset does not carry.
        local = torch.zeros((n, EDGE_DIM), dtype=x.dtype, device=x.device)
        if e.numel():
            local.index_add_(0, dst, e)
            deg = torch.zeros(n, dtype=x.dtype, device=x.device).index_add_(
                0, dst, torch.ones_like(dst, dtype=x.dtype)
            )
            local = local / deg.clamp(min=1.0).unsqueeze(1)
        h = self.patch(torch.cat([x, local], dim=1))
        he = self.edge_in(e) if e.numel() else e.new_zeros((0, h.shape[1]))
        for layer in self.layers:
            h = layer(h, he, src, dst)
        return self.head(h)


ENCODERS = {
    "edge_conditioned_sage": ProcessGnn,
    "edge_conditioned_gat": GatEncoder,
    "aagnet_gated_residual": GatedEncoder,
    "uvnet_local_patch": LocalPatchEncoder,
}


def clone_samples(samples, face_cols=None, edge_cols=None, drop_edges=False):
    out = []
    for s in samples:
        c = dict(s)
        if face_cols is not None:
            x = torch.zeros_like(s["x"])
            x[:, face_cols] = s["x"][:, face_cols]
            c["x"] = x
        if edge_cols is not None:
            e = torch.zeros_like(s["e"])
            e[:, edge_cols] = s["e"][:, edge_cols]
            c["e"] = e
        if drop_edges:
            c["src"] = torch.zeros((0,), dtype=torch.long)
            c["dst"] = torch.zeros((0,), dtype=torch.long)
            c["e"] = s["e"].new_zeros((0, EDGE_DIM))
        out.append(c)
    return out


def ece_from_probs(probs, y_true, bins=10):
    conf = probs.max(dim=1).values
    correct = (probs.argmax(dim=1) == y_true).float()
    total = len(y_true)
    ece = 0.0
    for b in range(bins):
        lo, hi = b / bins, (b + 1) / bins
        mask = (conf >= lo) & (conf < hi if b < bins - 1 else conf <= hi)
        if mask.any():
            ece += (mask.sum().item() / total) * abs(correct[mask].mean().item() - conf[mask].mean().item())
    return ece


def full_metrics(model, samples):
    """Compute full classification metrics with explicit latency measurement."""
    model.eval()
    started = time.perf_counter()
    logits_list = []
    with torch.no_grad():
        for s in samples:
            logits_list.append(model(s["x"], s["e"], s["src"], s["dst"]))
    elapsed_ms = (time.perf_counter() - started) * 1000.0
    y_true = torch.cat([s["y"] for s in samples])
    probs = torch.cat([F.softmax(logits, dim=1) for logits in logits_list])
    y_pred = probs.argmax(dim=1)
    conf = [[0] * CLASSES for _ in range(CLASSES)]
    for t, p in zip(y_true.tolist(), y_pred.tolist()):
        conf[t][p] += 1
    support = [sum(row) for row in conf]
    per_class = []
    for c in range(CLASSES):
        tp = conf[c][c]
        fp = sum(conf[r][c] for r in range(CLASSES)) - tp
        fn = support[c] - tp
        prec = tp / (tp + fp) if tp + fp else 0.0
        rec = tp / (tp + fn) if tp + fn else 0.0
        f1 = 2 * prec * rec / (prec + rec) if prec + rec else 0.0
        per_class.append({
            "key": CLASS_KEYS[c], "support": support[c], "accuracy": tp / support[c] if support[c] else None,
            "precision": prec, "recall": rec, "f1": f1,
        })
    total = sum(support)
    correct = sum(conf[c][c] for c in range(CLASSES))
    macro = lambda k: sum(c[k] for c in per_class) / CLASSES
    weighted = lambda k: sum(c[k] * c["support"] for c in per_class) / max(1, total)
    max_prob = probs.max(dim=1).values
    true_prob = probs.gather(1, y_true.unsqueeze(1)).squeeze(1)
    ece = ece_from_probs(probs, y_true)
    brier = ((probs - F.one_hot(y_true, CLASSES).float()) ** 2).sum(dim=1).mean().item()
    return {
        "faces": total, "parts": len(samples),
        "accuracy": correct / total if total else None,
        "precision_macro": macro("precision"), "precision_weighted": weighted("precision"),
        "recall_macro": macro("recall"), "recall_weighted": weighted("recall"),
        "macro_f1": macro("f1"), "weighted_f1": weighted("f1"),
        "per_class": per_class, "confusion_matrix": conf,
        "ece": ece, "brier": brier,
        "mean_max_prob": max_prob.mean().item(), "mean_true_prob": true_prob.mean().item(),
        "inference_ms_total": elapsed_ms,
        "inference_ms_per_part": elapsed_ms / max(1, len(samples)),
        "parameters": sum(p.numel() for p in model.parameters()),
        "_probs": probs, "_y_true": y_true,
    }


def strip_private(metrics):
    return {k: v for k, v in metrics.items() if not k.startswith("_")}


def fit_temperature(logits_list, y_true, lo=0.2, hi=12.0):
    best_t, best_ece = 1.0, float("inf")
    for i in range(60):
        t = lo + (hi - lo) * i / 59.0
        probs = torch.cat([F.softmax(logits / t, dim=1) for logits in logits_list])
        conf = probs.max(dim=1).values
        correct = (probs.argmax(dim=1) == y_true).float()
        ece = 0.0
        for b in range(10):
            l, h = b / 10.0, (b + 1) / 10.0
            mask = (conf >= l) & (conf < h if b < 9 else conf <= h)
            if mask.any():
                ece += (mask.sum().item() / len(y_true)) * abs(correct[mask].mean().item() - conf[mask].mean().item())
        if ece < best_ece:
            best_ece, best_t = ece, t
    return best_t, best_ece


def train_one(model, train, val, test, epochs, batch, lr, seed):
    opt = torch.optim.Adam(model.parameters(), lr=lr, weight_decay=1e-3)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)
    counts = torch.zeros(CLASSES)
    for s in train:
        for v in s["y"].tolist():
            counts[v] += 1
    weights = (counts.sum() / (counts.clamp(min=1.0) * CLASSES)).clamp(max=10.0)
    loss_fn = nn.CrossEntropyLoss(weight=weights, label_smoothing=0.05)
    best_state, best_val = None, -1.0
    for epoch in range(epochs):
        model.train()
        order = list(range(len(train)))
        random.Random(seed + epoch).shuffle(order)
        for start in range(0, len(order), batch):
            x, e, src, dst, y = collate([train[i] for i in order[start:start + batch]])
            opt.zero_grad()
            logits = model(x, e, src, dst)
            loss = loss_fn(logits, y)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 5.0)
            opt.step()
        scheduler.step()
        val_acc = evaluate(model, val)["accuracy"] or 0.0
        if val_acc > best_val:
            best_val = val_acc
            best_state = {k: v.detach().clone() for k, v in model.state_dict().items()}
    if best_state is not None:
        model.load_state_dict(best_state)
    train_m = full_metrics(model, train)
    val_m = full_metrics(model, val)
    test_m = full_metrics(model, test)
    return model, train_m, val_m, test_m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=160)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--lr", type=float, default=3e-3)
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    data = Path(args.data)
    graph_dir, label_dir = data / "Graph", data / "Label"
    ids = [p.stem for p in sorted(graph_dir.glob("*.json"), key=lambda p: (int(p.stem) if p.stem.isdigit() else 10**9, p.stem))
           if (label_dir / f"{p.stem}.xlsx").exists()]
    samples = []
    for sid in ids:
        try:
            samples.append(load_sample(graph_dir / f"{sid}.json", label_dir / f"{sid}.xlsx"))
        except Exception:
            pass
    random.Random(args.seed).shuffle(samples)
    n = len(samples)
    n_test = max(2, int(round(n * 0.15)))
    n_val = max(2, int(round(n * 0.15)))
    test, val, train = samples[:n_test], samples[n_test:n_test + n_val], samples[n_test + n_val:]
    node_mean, node_std, edge_mean, edge_std = compute_stats(train)
    for split in (train, val, test):
        standardize(split, node_mean, node_std, edge_mean, edge_std)

    variants = [
        ("baseline_face_all_edge_all", "edge_conditioned_sage", None, None, False),
        ("ablate_face_surface_normal_only", "edge_conditioned_sage", FACE_GROUPS["surface_and_normal"], None, False),
        ("ablate_face_position_area_only", "edge_conditioned_sage", FACE_GROUPS["position_and_area"], None, False),
        ("ablate_face_surface_type_only", "edge_conditioned_sage", FACE_GROUPS["surface_type"], None, False),
        ("ablate_edge_none", "edge_conditioned_sage", None, [], False),
        ("ablate_edge_vexity_only", "edge_conditioned_sage", None, EDGE_GROUPS["vexity"], False),
        ("ablate_edge_curve_vexity_only", "edge_conditioned_sage", None, EDGE_GROUPS["curve_and_vexity"], False),
        ("ablate_graph_topology_none", "edge_conditioned_sage", None, None, True),
        ("encoder_edge_conditioned_gat", "edge_conditioned_gat", None, None, False),
        ("encoder_aagnet_gated_residual", "aagnet_gated_residual", None, None, False),
        ("encoder_uvnet_local_patch", "uvnet_local_patch", None, None, False),
    ]

    results = {}
    for name, encoder, face_cols, edge_cols, drop_edges in variants:
        tr = clone_samples(train, face_cols, edge_cols, drop_edges)
        va = clone_samples(val, face_cols, edge_cols, drop_edges)
        te = clone_samples(test, face_cols, edge_cols, drop_edges)
        # Reset before model construction so every variant shares the exact
        # initialisation seed of the shipped train/process_gnn.py baseline.
        torch.manual_seed(args.seed)
        random.seed(args.seed)
        model = ENCODERS[encoder]()
        model, tr_m, va_m, te_m = train_one(model, tr, va, te, args.epochs, args.batch, args.lr, args.seed)
        results[name] = {
            "encoder": encoder,
            "face_cols": face_cols if face_cols is not None else "all",
            "edge_cols": edge_cols if edge_cols is not None else "all",
            "drop_graph_edges": drop_edges,
            "train": strip_private(tr_m),
            "val": strip_private(va_m),
            "test": strip_private(te_m),
        }
        print(f"{name:36s} val_acc={va_m['accuracy']:.4f} test_acc={te_m['accuracy']:.4f} macro_f1={te_m['macro_f1']:.4f} ece={te_m['ece']:.4f}", flush=True)

    # TASK-30: calibration, rejection and OOD on the baseline configuration.
    torch.manual_seed(args.seed)
    random.seed(args.seed)
    base = ENCODERS["edge_conditioned_sage"]()
    base, _, val_m, test_m = train_one(base, train, val, test, args.epochs, args.batch, args.lr, args.seed)
    base.eval()
    with torch.no_grad():
        val_logits = [base(s["x"], s["e"], s["src"], s["dst"]) for s in val]
        test_logits = [base(s["x"], s["e"], s["src"], s["dst"]) for s in test]
    y_val = val_m["_y_true"]
    y_test = test_m["_y_true"]
    temperature, val_ece = fit_temperature(val_logits, y_val)
    val_probs = torch.cat([F.softmax(l / temperature, dim=1) for l in val_logits])
    test_probs = torch.cat([F.softmax(l / temperature, dim=1) for l in test_logits])
    test_ece_calibrated = ece_from_probs(test_probs, y_test)
    rejection = []
    for threshold in [0.0, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9]:
        for probs, y, tag in ((val_probs, y_val, "val"), (test_probs, y_test, "test")):
            conf = probs.max(dim=1).values
            keep = conf >= threshold
            rejection.append({
                "split": tag, "threshold": threshold,
                "coverage": keep.float().mean().item(),
                "accuracy_on_kept": (probs.argmax(1)[keep] == y[keep]).float().mean().item() if keep.any() else None,
            })

    # OOD score: mean standardised Mahalanobis-like L2 distance of face features
    # to the training class-unconditional mean, aggregated per part.
    train_x = torch.cat([s["x"] for s in train], dim=0)
    mu = train_x.mean(dim=0)
    sigma = train_x.std(dim=0, unbiased=False).clamp(min=1e-6)
    def ood_scores(split):
        return [(((s["x"] - mu) / sigma).pow(2).sum(dim=1).mean().sqrt()).item() for s in split]
    val_ood, test_ood = ood_scores(val), ood_scores(test)
    cutoff = sorted(val_ood)[int(0.9 * len(val_ood))]  # 90% in-distribution on validation
    ood_test = [score > cutoff for score in test_ood]
    test_part_acc = []
    face_offset = 0
    for s in test:
        n_faces = s["y"].shape[0]
        part_probs = test_m["_probs"][face_offset:face_offset + n_faces]
        test_part_acc.append((part_probs.argmax(1) == s["y"]).float().mean().item())
        face_offset += n_faces
    ood_report = {
        "score": "mean per-face standardised L2 distance to training feature mean",
        "val_p90_cutoff": cutoff,
        "test_flagged_ood_parts": sum(ood_test),
        "test_total_parts": len(ood_test),
        "accuracy_flagged": sum(a for a, f in zip(test_part_acc, ood_test) if f) / max(1, sum(ood_test)),
        "accuracy_in_distribution": sum(a for a, f in zip(test_part_acc, ood_test) if not f) / max(1, len(ood_test) - sum(ood_test)),
        "note": "合成数据上的分布外实验，仅用于验证拒绝机制；不代表真实工业 OOD 能力。",
    }

    report = {
        "schema": "drafton.ai.ablation.v1",
        "dataset": "upstream synthetic generator (Apache-2.0); NOT real industrial operation labels",
        "split": {"train": len(train), "val": len(val), "test": len(test)},
        "settings": {"epochs": args.epochs, "batch": args.batch, "lr": args.lr, "seed": args.seed},
        "face_feature_groups": FACE_GROUPS,
        "edge_feature_groups": EDGE_GROUPS,
        "variants": results,
        "uncertainty": {
            "fitted_temperature": temperature,
            "val_ece_at_temperature": val_ece,
            "test_ece_uncalibrated": test_m["ece"],
            "test_ece_calibrated": test_ece_calibrated,
            "rejection_curve": rejection,
            "ood": ood_report,
            "note": "生产推理器与 AiPrediction.confidence 未改动；该报告仅为离线实验。",
        },
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print("report written to", out)


if __name__ == "__main__":
    main()
