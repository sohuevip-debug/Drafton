# 第四阶段：VIRL 制造性能模型接入审计与隔离说明

## 1. 上游情况

- 仓库：<https://github.com/parksandrecfan/VIRL>（压缩包取自 `D:\navifuse\yl`，SHA-256 见 `phase1-audit.md`）
- 许可证：MITNC-1.0（MIT + "NO CLAUDE" 附加条款）
- 内容：`pretrain.py`、`few_shot_exp.py`、数据加载器与模型定义；输出为 4 个标量回归头：
  CNC 加工时间、增材打印时间、最大 von Mises 残余应力、recoat 刮刀干涉百分比。
- 依赖：上游训练脚本依赖 `deGravity/automate`、`deGravity/hybridbrep`（未随压缩包提供）。

## 2. 权重与数据缺口（实测）

1. 仓库内**不含任何权重文件**。
2. 基础预训练权重与四项任务仿真标签托管于 CMU Box 共享链接：请求返回 `301 -> cmu.app.box.com`，本机访问得到 HTTP 502（代理 CONNECT 失败）。
3. 上游**未发布四项下游任务的回归头权重**（`few_shot_exp.py` 需在任务标签上自行训练 / 微调头）。

结论：既不满足"原版权重可用"，也不满足"原版公开标注数据可用"，无法在不造假的前提下输出任何数值预测。

## 3. 本次处理（隔离，不输出预测值）

在 `AAG-rs/src/manufacturing/registry.rs` 中登记 4 个模型描述符，均设置
`known_gap = Some(AvailabilityGap::TaskHeadNotTrained)`：

| 模型 ID | 任务 | 粒度 | 状态 |
| --- | --- | --- | --- |
| `virl-cnc-time` | `cnc_machining_time` | Part | Unavailable（隔离） |
| `virl-additive-time` | `additive_print_time` | Part | Unavailable（隔离） |
| `virl-residual-stress` | `residual_stress` | Part | Unavailable（隔离） |
| `virl-recoat-collision` | `powder_recoat_collision` | Part | Unavailable（隔离） |

- 注册表 `resolve()` 对 `known_gap` 直接返回 `Unavailable { gap, detail }`，不检查文件、不加载。
- `builtin_runtime()` **不为 VIRL 注册加载器**；`InferenceRuntime::run()` 在权重不可用时返回
  `status = Failed`、`value` 为空（不产生任何数值），并保留缺口原因。
- 未新增任何随机/占位/经验公式回退；未引入 Python 运行时依赖。
- 上游许可证为 MITNC-1.0，若后续获取权重需单独复核附加条款与分发方式。

## 4. 解除隔离所需条件（后续可执行项）

1. 获取 CMU Box 上的基础预训练权重与任务标签（或提供可用的镜像/离线副本）。
2. 在任务标签上训练四个下游回归头（Python 离线训练，EXPORT 到 safetensors）。
3. 在 `registry.rs` 去掉 `known_gap`，在 `mod.rs` 为 4 个模型注册 Candle 加载器。
4. 补充 Rust/Python 数值一致性测试与精度统计后再将 `default_enabled` 置 `true`。
