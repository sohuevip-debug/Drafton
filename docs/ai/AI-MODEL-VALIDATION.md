# AI 模型验证记录

## Process-GNN (`process-gnn`)

- 权重：`AAG-rs/assets/process_gnn/weights.safetensors`，195,476 字节，SHA-1 `914d8685107c0d3be57c6b73dfe5db2d56cd8e7e`。
- 训练协议：`process-gnn-rust-v1`，10 维面属性 / 16 维边属性，边条件 GraphSAGE 2 层 / 隐藏 64 / 9 类减材加工工步。
- 适用范围：`cnc_machining`，单实体精确 B-Rep，面级预测；softmax 未校准，不输出置信度。
- 独立测试集：48 零件 / 1312 面；面级准确率 0.4367、macro-F1 0.2826（多数类基线 0.399）。
- Python/Rust 一致性：`AAG-rs/tests/process_gnn_parity.rs` logits/probs 误差 < 5e-4。
- 校准与不确定性（TASK-26/29，`AAG-rs/train/process_gnn/calibration.py` + `calibration-report.json`）：未校准 ECE=0.3807、Brier=0.9780、平均最大 softmax 0.8175 vs 平均真实类概率 0.4240；在验证集拟合温度 T=4.65 后测试集 ECE=0.0733、Brier=0.9692，准确率不变（0.4367）。结论：原始 softmax 严重过置信，因此 `AiPrediction.confidence` 保持 `None`；生产推理器未改动。
- 状态：Validated（基线能力，非原版权重，精度未达 75%/65% 目标）。

## BenDFM / BenDFM-U

- 原版仓库：`https://github.com/UGent-CVAMO/bendfm`（MIT，2026-03-18）。
- 数据集：`https://zenodo.org/records/18622958`（GPL-3.0-or-later，`data.tar.gz` 3,136,811,782 字节，HTTP 206 可访问）。
- 实测下载速率：约 25 KB/s（40 s 获取 1,000,396 字节）→ 全量下载约 35 小时，当前受限。
- 标签核实（`example_files/0_labels.json`）：`y_tool_collision`、`y_unfolding_collision` 为 0/1 整数标签；另有 `sheet_thickness`、`min_bend_radius`、`total_bends` 等。
- 原版训练入口：`benchmark/train/uvnet.py --data_dir data/bendfm --label_key y_tool_collision`（及 `data/bendfm_u` + `y_unfolding_collision`）。
- 预训练权重：仓库与 Zenodo 记录未提供公开预训练权重。
- 状态：DatasetUnavailable（下载带宽阻塞）+ WeightsUnavailable；无 Rust Predictor、无实际推理、无准确率验证。

## VIRL 四项任务

- 原版仓库：`https://github.com/parksandrecfan/VIRL`（LICENSE: NOASSERTION / Other）。
- 审计结果：含 `pretrain.py`、`pretrain.json`、`few_shot_exp.py`、`config`，无发布的任务头权重与制造仿真标签。
- 状态：TaskHeadNotTrained（CNC 时间、增材时间、残余应力、铺粉碰撞四项均未训练、未推理、未验证）。
