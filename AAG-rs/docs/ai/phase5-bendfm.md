# 第五阶段：BenDFM / BenDFM-U 钣金模型接入审计与隔离说明

## 1. 上游情况

- 仓库：<https://github.com/UGent-CVAMO/bendfm>（压缩包取自 `D:\navifuse\yl`，SHA-256 见 `phase1-audit.md`）
- 许可证：MIT
- 内容：UV-Net 特征提取 + 钣金折弯可行性训练的 PyTorch 脚本；依赖 DGL / PyTorch Lightning。
- 标签：`y_tool_collision`、`y_unfolding_collision`、`num_punch_collisions`、`num_die_collisions`，`sequence.json` 含 `collision_self / punch / die`；**不存在独立的"折弯可行性"布尔标签**，可行性需由工具/冲头/凹模碰撞与展开碰撞派生。
- 数据集：BenDFM 与 BenDFM-U（约 20,000 个零件），Zenodo record `18622958`，`data.tar.gz` 3,136,781,782 字节。本机实测下载速率约 54 KB/s（预计约 16 小时），未在开发窗口内下载；仓库仅附带 5 个示例零件。

## 2. 权重与数据缺口（实测）

1. 仓库内**不含任何预训练权重**，仅提供训练脚本。
2. 公开数据集未获取（超时与带宽限制），无法在本窗口完成训练与精度验证。
3. 无"折弯可行性"独立标签，需在业务层由碰撞预测派生，并显式标记派生来源。

## 3. 本次处理（隔离，不输出预测值）

在 `registry.rs` 登记 3 个模型描述符，均设置
`known_gap = Some(AvailabilityGap::DatasetUnavailable)`：

| 模型 ID | 任务 | 粒度 | 状态 |
| --- | --- | --- | --- |
| `bendfm-feasibility` | `bend_feasibility` | Part | Unavailable（隔离） |
| `bendfm-tool-collision` | `bend_collision` | Part | Unavailable（隔离） |
| `bendfm-unfold-overlap` | `unfold_overlap` | Part | Unavailable（隔离） |

- `builtin_runtime()` 不为 BenDFM 注册加载器；`run()` 返回 `status = Failed` 且不含预测值。
- 未使用随机数、占位算法或未训练网络冒充能力；未加入 Python 运行时依赖。
- Drafton 第七阶段 Ribbon 仍显示"折弯评估 / 碰撞预测 / 展开评估"按钮，但按注册表可用性
  **禁用**，并提示"数据集/权重不可用（隔离）"。

## 4. 解除隔离所需条件（后续可执行项）

1. 下载 Zenodo `18622958` 的 `data.tar.gz`（或提供离线副本）并核对校验和。
2. 用上游脚本离线训练 UV-Net 分类/回归头，导出 safetensors 与标准化统计。
3. 在 `registry.rs` 移除 `known_gap`，在 `mod.rs` 注册 Candle 加载器。
4. "折弯可行性" 由 `y_tool_collision` + 冲头/凹模碰撞数派生时，结果标注 `derived = true`。
5. 完成 Rust/Python 一致性测试与精度统计后再默认启用。
