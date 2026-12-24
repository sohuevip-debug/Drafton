# BenDFM / BenDFM-U 训练目录（TASK-20~25）

原版仓库：`https://github.com/UGent-CVAMO/bendfm`（MIT，本地审计副本 `D:/navifuse/yl/bendfm`）。

## 实际状态：BLOCKED（非占位实现）

- 原版训练入口：`benchmark/train/uvnet.py --data_dir data/bendfm --label_key y_tool_collision`（及 `data/bendfm_u` + `y_unfolding_collision`）。
- 依赖：PyTorch Lightning、scikit-learn、原版 UV-Net 图数据集；本机 Python 仅有 `torch 2.16.0+cpu`、`numpy 2.5.4`、`scipy 1.14.1`、`cadquery 2.8.0`、`OCP 7.9.3.1`，缺少 `lightning` 与 `sklearn`。
- 数据集：Zenodo `18622958`，`data.tar.gz` 3,136,811,782 字节，GPL-3.0-or-later；实测下载速率约 25 KB/s，全量约 35 小时；无公开预训练权重。
- 样例：`example_files/0..5_{labels,sequence}.json`（共 6 件，含 `y_tool_collision` / `y_unfolding_collision` 与逐折弯 `collision_punch` / `collision_die` 标签），但缺少对应的 B-Rep UV-Net 图数据，不能替代原版 UV-Net 训练。

## 恢复条件

1. 取得完整 `data.tar.gz` 或合法镜像，并校验大小与摘要。
2. 安装 `pytorch-lightning`、`scikit-learn`，按原版命令训练并导出权重。
3. 导出 Rust/Candle 可加载的 safetensors 权重，登记 SHA-256 至 `assets/manufacturing/model-manifest.json`。
4. 实现与 Python 输出一致的 Rust Predictor，并完成独立测试集评估后方可标记 DONE。

在此之前，模型状态保持 `DatasetUnavailable + WeightsUnavailable + PredictorUnavailable`，不输出任何预测值。
