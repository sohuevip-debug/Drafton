# 实际阻塞记录

## B-01：BenDFM / BenDFM-U 全量数据集下载带宽（TASK-19 ~ TASK-25）

- 资源：`https://zenodo.org/api/records/18622958/files/data.tar.gz/content`，3,136,811,782 字节，GPL-3.0-or-later。
- 已尝试：`curl -L -r 0-1048575` 范围请求验证有效性与吞吐；返回 HTTP 206，1,000,396 字节 / 40 s ≈ 25 KB/s。
- 结论：按该速率全量下载约 35 小时，无法在本轮开发周期内完成；且不提供公开预训练权重，因此不能执行原版独立推理或正式训练。
- 已推进：获取并审计原版 MIT 仓库（`D:/navifuse/yl/bendfm`）、核实 `y_tool_collision` / `y_unfolding_collision` 标签与 UV-Net 训练入口、获取 6 个样例零件用于输入协议对照。
- 解除条件：获得镜像/更快链路或授权数据集副本，或允许用样例完成小规模训练链路验证（不得标记为生产模型）。

## B-02：VIRL 四项任务无权重与任务头（TASK-34 ~ TASK-38）

- 资源：`https://github.com/parksandrecfan/VIRL`（NOASSERTION 许可）。
- 已尝试：审计仓库根目录与 `pretrain.json` / `pretrain.py`；未发现发布的 CNC 时间、增材时间、残余应力、铺粉碰撞权重、任务头或对应仿真标签。
- 结论：四项均保持 TaskHeadNotTrained，不生成任何替代公式或预测值。

## B-03：Process-GNN 精度与训练数据规模（TASK-26 ~ TASK-31）

- 当前：自建合成 320 零件 / 8646 面，测试集 48 零件 / 1312 面，准确率 0.4367 / macro-F1 0.2826（多数类基线 0.399）。
- 阻塞：缺少 1000+ 带可靠真实加工工步标签的工业模型；不得以几何特征标签冒充真实工艺标签，不得通过修改测试集提高准确率。
- 结论：第一轮 75%/65% 目标未达到，保持 TASK-26~31 为 PENDING。

## B-04：STEP 导入残余精确恢复缺口（TASK-03）

- Cabinet 3：41/41 精确实体中 33 个来自 CAD-IR `brep_bin` 正式恢复，8 个来自 XDE 受控回退；W00011870：8/8 中 1 个正式恢复、7 个 XDE 回退。
- Geometry 2（开放壳 `SHELL`）仍被 `step_snapshot` 拒绝为 `Open shell in solid`，仅保留显示网格；XDE 回退对其返回空/无效实体。
- 结论：XDE 作为受控兼容回退已分别统计，开放壳的 CAD-IR 正式恢复仍需后续修复，未放宽几何验证条件。
