# 第三阶段：制造工艺选择 GNN 迁移与验证

## 1. 结论

- 上游仓库只含**合成数据集生成器**与图结构定义（`Graph/*.json`：10 维面属性、16 维边属性、
  COO 面邻接；`Label/*.xlsx`：面级工艺标签 1..9），**没有网络结构、训练脚本或任何权重**。
- 因此按任务书"如必须重新训练"的路径：使用上游生成器产出数据 → 新建并训练面级图神经网络 →
  导出 safetensors → Rust/Candle 推理与 Python 端逐张量一致性验证。
- 本模型**不是原版权重、不是原版网络、不是原论文数据集**，所有文档、注册表描述与结果
  provenance 均已显式标注。

## 2. 离线数据生成（仅开发期）

- 生成器运行需要一个 `OCC`（pythonocc）到 `OCP`（cadquery 自带）的兼容层，位于
  `D:\navifuse\ai-work\gnn-repo\OCC\`（不进入 Drafton/AAG-rs 生产代码）。
- 对上游 `main.py` 的改动（工作副本）：支持 `GNN_PARTS` / `GNN_START` 环境变量、单件异常
  记录并跳过、已存在样本跳过；无算法改动。
- 生成结果：`D:\navifuse\ai-work\gnn-repo\data`，**320 个有效零件 / 8646 个面**，
  9 类面分布：粗车 1072、粗铣 3457、钻孔 1300、精车 218、精铣 830、钻孔与铰孔 357、
  车削与磨削 216、铣削与磨削 1096、钻孔与磨削 100。

## 3. 网络与协议（`process-gnn-rust-v1`）

- 输入标准化：面/边属性分别按训练集均值与标准差标准化（标准差下限 1e-6）。
- `node_in: 10→64` + LayerNorm；`edge_in: 16→64` + LayerNorm。
- 2 个边条件消息传递层：`msg = ReLU(Linear([h_src, h_dst, h_edge]))`，按目标面均值汇聚；
  `h = LayerNorm(h + ReLU(Linear([h, pooled])))`。
- 分类头：`Linear(64→64) → ReLU → Linear(64→9)`，softmax 输出面级工艺概率。
- Python 离线训练脚本：`AAG-rs/train/process_gnn.py`；Rust 推理实现：
  `AAG-rs/src/manufacturing/process_gnn.rs`；权重：`AAG-rs/assets/process_gnn/weights.safetensors`
  （195,476 字节，SHA-1 `914d8685107c0d3be57c6b73dfe5db2d56cd8e7e`）。

## 4. 训练与精度

- 划分：随机 320 零件 → train 224 / val 48 / test 48（按零件划分，无面级泄漏）。
- 训练：160 epochs，Adam(lr 3e-3, wd 1e-4)，类别加权交叉熵，CosineAnnealingLR，按最佳
  val accuracy 保存。
- 测试集（48 零件 / 1312 面）：
  - **面级准确率 0.4367**
  - **macro-F1 0.2826**
  - 多数类（粗铣）基线 0.399
- 各类测试集 support / precision / recall：
  粗车 178/0.56/0.54；粗铣 528/0.59/0.54；钻孔 200/0.58/0.61；精车 36/0.12/0.11；
  精铣 114/0.12/0.11；钻孔与铰孔 59/0.29/0.29；车削与磨削 29/0.08/0.10；
  铣削与磨削 151/0.16/0.19；钻孔与磨削 17/0.05/0.06。
- 精度说明：模型容量/数据量有限，对少数类识别弱，仅比多数类基线略高。该结果如实写入
  `assets/process_gnn/metrics.json` 与注册表描述，未夸大为可用级精度；已尝试
  dropout + label smoothing + 更强 weight decay 的对照实验（test acc 0.4337，macro-F1 0.3018），
  未采用。
- 置信度：softmax 未校准，`AiPrediction.confidence` 保持 `None`，并在 provenance 说明。

## 5. Rust 推理与一致性

- `ProcessGnnModel::load` 校验 `weights.safetensors` 张量清单（28 个张量的名称/形状/F32）。
- `ProcessGnnPredictor` 实现 `Predictor`：每面输出
  `PredictionValue::Probabilities`（9 类，类序与上游标签 1..9 一致），
  `granularity = Face`，`entity.topology_id = face_id`。
- `aggregate_part_process` 提供面级概率均值派生的零件级汇总，`derived = true`，
  不冒充原版模型输出。
- 测试：
  - `tests/process_gnn_parity.rs::rust_forward_matches_python_reference`：夹具图 1312 面
    与 Python logits/probs 最大误差 < 5e-4，argmax 一致。
  - `tests/process_gnn_parity.rs::runtime_runs_registered_process_gnn_end_to_end`：
    注册表（摘要校验）→ 运行时按需加载 → 面级结果 → 缓存命中（hit=1, miss=1, load_count=1）。
  - `tests/process_gnn_parity.rs::isolated_models_never_produce_values`：隔离模型只返回失败、
    不加载、无预测值。
  - `cargo test -p aag-rs --offline --lib`：9 passed；全目标测试 9+1(ignored)+6+3+3 passed。

## 6. 遗留限制

1. 数据集为本次新建合成数据，非原论文数据集，分布与真实零件存在差距。
2. 面级准确率有限（见上），业务层应展示精度提示，不将结果作为唯一决策依据。
3. 面级结果向 Drafton 实际 CAD 面的映射（`triangle_cad_face_ids` / 图特征构建）在第六、
   七阶段完成；当前 AAG-rs 只接受上游图 JSON 结构作为 payload。
