# AI 模型验证记录

## Process-GNN (`process-gnn`)

- 权重：`AAG-rs/assets/process_gnn/weights.safetensors`，195,476 字节，SHA-1 `914d8685107c0d3be57c6b73dfe5db2d56cd8e7e`。
- 训练协议：`process-gnn-rust-v1`，10 维面属性 / 16 维边属性，边条件 GraphSAGE 2 层 / 隐藏 64 / 9 类减材加工工步。
- 适用范围：`cnc_machining`，单实体精确 B-Rep，面级预测；softmax 未校准，不输出置信度。
- 独立测试集：48 零件 / 1312 面；面级准确率 0.4367、macro-F1 0.2826（多数类基线 0.399）。
- Python/Rust 一致性：`AAG-rs/tests/process_gnn_parity.rs` logits/probs 误差 < 5e-4。
- 校准与不确定性（TASK-26/29，`AAG-rs/train/process_gnn/calibration.py` + `calibration-report.json`）：未校准 ECE=0.3807、Brier=0.9780、平均最大 softmax 0.8175 vs 平均真实类概率 0.4240；在验证集拟合温度 T=4.65 后测试集 ECE=0.0733、Brier=0.9692，准确率不变（0.4367）。结论：原始 softmax 严重过置信，因此 `AiPrediction.confidence` 保持 `None`；生产推理器未改动。
- 状态：Validated（基线能力，非原版权重，精度未达 75%/65% 目标）。

### 输入消融与编码器对比（TASK-28 ~ TASK-31）

脚本：`AAG-rs/train/process_gnn/ablation.py`；报告：`AAG-rs/train/process_gnn/ablation-report.json`。
固定划分 224/48/48（seed=42，15% 验证/15% 测试），11 个变体均在同一代码路径、相同初始化种子下训练 160 epoch；生产权重与 Rust 推理器未改动。

复现口径说明：已发布权重独立实测 0.4367 / macro-F1 0.2826；同 seed 重跑 `train/process_gnn.py` 得 0.4070 / 0.3108；消融基线（同划分同种子）0.3948 / 0.3055。训练对初始化与运行环境敏感，因此变体之间只比较相对差异，不与已发布权重绝对值混用。

| 变体 | 测试 Accuracy | 测试 Macro-F1 | 测试 ECE | 结论 |
|---|---:|---:|---:|---|
| `baseline_face_all_edge_all` | 0.3948 | 0.3055 | 0.1022 | 对照基线 |
| `ablate_face_surface_normal_only` | 0.4367 | 0.2833 | 0.1643 | 曲面类型/法向是主要判别信息，Accuracy 最高但 Macro-F1 略低 |
| `ablate_face_position_area_only` | 0.3102 | 0.2513 | 0.1276 | 仅位置/面积明显下降（-8.46pp） |
| `ablate_face_surface_type_only` | 0.3864 | 0.2476 | 0.1309 | 缺法向与凹凸信息时少数类退化 |
| `ablate_edge_none` | 0.3506 | 0.2482 | 0.1216 | 移除边属性下降（-4.42pp） |
| `ablate_edge_vexity_only` | 0.3819 | 0.2525 | 0.1059 | 边凹凸性贡献最大，完整边几何未带来稳定增益 |
| `ablate_edge_curve_vexity_only` | 0.3857 | 0.2568 | 0.1160 | 曲线类型/闭合标志增益有限 |
| `ablate_graph_topology_none` | 0.3483 | 0.2454 | 0.1249 | 图邻接贡献 -4.65pp，拓扑不可省略 |
| `encoder_edge_conditioned_gat` | 0.3415 | 0.2554 | 0.0556 | 校准最好但准确率最低，不采用 |
| `encoder_aagnet_gated_residual` | 0.3681 | 0.2831 | 0.1138 | Macro-F1 与基线接近，无显著提升 |
| `encoder_uvnet_local_patch` | 0.3742 | 0.2916 | 0.1091 | Macro-F1 最高但 Accuracy 低于基线，不替换生产编码器 |

结论（TASK-29）：没有任何对比编码器在 Accuracy 与 Macro-F1 上同时显著超过现有 edge-conditioned GraphSAGE 基线，按“不盲目增加网络复杂度”要求保留现有结构。

不确定性与拒绝（TASK-30）：重训基线在验证集拟合 T=1.40 后测试 ECE 0.1052→0.1051（几乎无改善；已发布权重 T=4.65 时 ECE 0.3807→0.0733）；最大 softmax 阈值 0.5 时覆盖率 13.3%、保留样本准确率 49.4%（全量 40.2%），0.4 时覆盖率 25.4%、准确率 48.3%，均未达到可靠拒绝门槛；以标准化面特征距训练集均值的 L2 距离作 OOD 分数（验证集 p90=3.4955），标出 7/48 个测试零件，其准确率 0.3917 vs 分布内 0.4062，区分度不足，不得用于生产拒绝。生产 `AiPrediction.confidence` 保持 `None`。

精度回归（TASK-31）：上述 11 组均输出完整指标（Precision/Recall、Macro/Weighted-F1、逐类准确率、混淆矩阵、ECE、Brier、推理耗时/零件、参数量），见 `ablation-report.json`。第一轮目标 Accuracy ≥75%、Macro-F1 ≥65% 仍未达到；根因是训练数据仅为上游合成几何特征标签，缺少 1000+ 带可靠真实加工工步标签的工业模型（B-03），不能通过删除类别或调整测试集获得虚假高准确率。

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
