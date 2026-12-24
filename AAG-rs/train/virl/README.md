# VIRL 训练目录（TASK-32~38）

原版仓库：`https://github.com/parksandrecfan/VIRL`（LICENSE: NOASSERTION / Other）。

## 实际状态：BLOCKED（TaskHeadNotTrained）

- 审计确认仓库含 `pretrain.py`、`pretrain.json`、`few_shot_exp.py`、`config`，但未发布四项下游任务头权重与制造仿真标签。
- 原版基础预训练权重托管于 CMU Box 共享链接，本机访问返回 HTTP 502（代理 CONNECT 失败）。
- 四项任务（CNC 加工时间、增材制造时间、残余应力、铺粉碰撞风险）均保持 `TaskHeadNotTrained`，无 Rust Predictor、无推理、无验证指标。

## 恢复条件

1. 取得原版基础预训练权重与四项任务仿真/实测标签，并确认许可证允许分发。
2. 按原版 `few_shot_exp.py` 训练四个任务头，保存可复现训练记录与权重摘要。
3. 复用同一图编码器实现 Rust Predictor（禁止为四项任务重复实现四套编码器）。
4. 在独立测试集上输出 MAE/RMSE/MAPE/R² 或 Precision/Recall/F1/ROC-AUC/PR-AUC 后方可逐项标记 DONE。

在此之前，禁止用几何体积/面积公式或固定概率冒充 VIRL 预测。
