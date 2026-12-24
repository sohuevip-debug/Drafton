# AAG-rs

Rust-native CPU inference port of [AAGNet](https://github.com/whjdark/AAGNet), pinned to upstream `e0e36b7a12a7f01a29d7be36efc22730d293a1bd`, MFInstSeg full checkpoint. No Python, DGL, LibTorch, CAD kernel, or subprocess in the production crate.

## Phase 1

- Original `.pth` checkpoint reader via Candle; optional safetensors reader. Parameters checked against fixed architecture; no random fallback.
- Single-solid directed graph input: face ID, 10 face attributes, 12 edge attributes, 7x5x5 UV grids. Edge ordering preserved.
- Original preprocessing statistics; std < 1e-8 replaced by one. Geometry must be scaled before extraction, not by this crate.
- CNN grid encoding, attribute encoding, incoming PNA sum/max, graph normalization, residual scales, shared second/third block, local/global fusion, semantic/instance/bottom logits.
- Preserve upstream positional MLP argument behavior (ReLU plus post-norm in NodeMPNN); dropout disabled in evaluation.
- CPU F32 only. No batching or CAD extraction in this phase. Dense instance output remains quadratic and capped at 4096 faces; streaming feature output supports up to 32768 faces (policy cap; benchmarks cover up to 16384). Full MFInstSeg class mapping is verified against upstream generator and feature metric script.

## Build and verify

```sh
cargo test --all-targets
git clone https://github.com/whjdark/AAGNet.git upstream
git -C upstream checkout e0e36b7a12a7f01a29d7be36efc22730d293a1bd
export AAGNET_CHECKPOINT="$PWD/upstream/weights/weight_on_MFInstseg.pth"
cargo test --test checkpoint -- --ignored
cargo run --release --bin aag-infer -- "$AAGNET_CHECKPOINT" graph.json
```

Pinned `.pth` via `Model::load_pretrained` enforces byte size and Git blob digest. Original checkpoint Git blob: `cba2f05c35b83e89c757f7a7797f10de0a821355`. Do not download untrusted checkpoints. Weights are obtained from the original repository, not redistributed here.

`graph.json` uses GraphInput from src/graph.rs: face_ids, face_attr, edge_src, edge_dst, edge_attr, face_grid (each row flattened in channel-first order). For original extractor JSON use GraphInput::from_upstream_json with independently supplied face IDs.

## Acceptance gates

1. CI Rust compile on Ubuntu/Windows and original-weight finite output smoke test.
2. CI runs the unchanged upstream Python model **only as a reference test**, compares the three outputs (max tolerance 2e-4 + relative 1e-4) and classification/threshold equality on deterministic directed graphs. This is not a production dependency.
3. Real MFInstSeg graph corpus parity and accuracy: pending. Synthetic logits parity alone is not feature accuracy.
4. CAD-IR/OCCT gAAG adapter and Quiddity/Haecceity fusion are later phases; no Drafton changes.

MIT: original source copyright retained in LICENSE. Upstream model and dataset are not bundled. 

## Corpus regression (phase 1 continuation)

The Rust evaluator streams official `aag/graphs.json` ([sample ID, graph] array), joins original `labels/<id>.json`, and uses original `MFInstseg_partition/test.txt`. Dataset row IDs are local indices, not CAD topology IDs. It rejects missing, invalid and duplicate samples rather than silently reducing the denominator. Noncanonical instance labels are interpreted exactly as the original parser_label, raw pair labels preserved and audit records emitted.

```sh
cargo build --release --bins
# dataset root must contain aag/graphs.json, aag/attr_stat.json, labels/
# Python test-only oracle, same CPU weights, actual unchanged upstream proposals:
python tests/oracle/corpus.py upstream data upstream/MFInstseg_partition/test.txt 100 ref.jsonl
target/release/aag-eval upstream/weights/weight_on_MFInstseg.pth data upstream/MFInstseg_partition/test.txt 100 report.json ref.jsonl
# Repeat for 1000 and all (all official held-out test IDs, not training data).
target/release/aag-bench upstream/weights/weight_on_MFInstseg.pth 4096
```

Report: semantic class precision/recall/F1/IoU (25 classes), recognition count and exact instance localization (24 classes), greedy matched face IoU with unmatched GT counted as zero, pair and bottom scores, original model metrics and logits/decision parity, missing/failed samples. Undefined metrics use null rather than upstream's artificial perfect score for absent classes. The upstream postprocess and ground-truth parser are also evaluated independently; bottom IDs are additional attached data. No reference means no parity gate pass. Graph input does not generate B-Rep; test-only upstream extractor validates the checked-in 27-face labeled STEP. Official corpus is external; CI attempts download from author Google Drive, with acquisition failures reported explicitly.

Peak RSS is Linux process high-water mark including model/input/output, not just tensor size. Synthetic scaling is not CAD accuracy. Drafton adapter not implemented until full held-out parity/coverage is demonstrated.

## Release candidate 0.2.0-rc.1

Versioned model contract: `assets/model-manifest.json`, `SCHEMA_VERSION=1`. Release candidate, not a stable release; no crates.io publishing performed.

- `Model::load_pretrained`: verified exact upstream checkpoint (trusted weights only).
- `Model::predict`: legacy dense logits, limited to 4096 faces to bound quadratic memory.
- `Model::predict_features`: whole-graph encoding plus blockwise all-pair decoder and greedy postprocess; returns face IDs, semantic/bottom logits and features, not a dense matrix.
- `Model::visit_logits`: caller-controlled row block (1..1024) and streaming callback, exact directed logits in source row order. Compute remains quadratic; no graph subdivision or cross-block feature loss.
- UV and edge messages process fixed-size chunks; no approximate pruning. Default stream block 128.
- CLI: `aag-infer weights.pth graph.json --features` for linear-size output. Legacy dense CLI unchanged. Custom safetensors are explicitly not the pinned pretrained weights.

CI prepares official 100/1000/all prefix archives in one pass, runs them sequentially and uploads JSON + per-class CSV (24 non-stock classes, both model metrics) immediately per tier. Original label parser output is checked case-by-case. Unknown/wrong label schema still fails. Do not treat label anomalies as repaired annotations. `cargo package` builds local RC artifact; stable release and Drafton integration require the full regression gate.
