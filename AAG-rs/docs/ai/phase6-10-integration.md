# 第六至第十阶段：Drafton 集成、Ribbon、属性栏、报告与发布

本文件记录 AI 评估预测模块在 Drafton 业务层与界面层的落地情况、验证结果与已知边界。
模型侧（第一至第五阶段）见 `phase1-audit.md`、`phase3-process-gnn.md`、`phase4-virl.md`、`phase5-bendfm.md`。

## 1. 模块与数据流

- 业务层与界面代码：`Drafton/src/ai.rs`（由 `main.rs` 以 `mod ai;` 挂载），`MyCadApp` 新增字段 `ai: ai::AiState`。
- 入口：新增一级 Tab **AI 评估预测**（位于 DFM 分析右侧、帮助左侧）；无头接口 `drafton --ai-report model.step out.json`。
- 复用：`occt-topology::extract_process_graph`（与训练数据生成器同口径的 10 维面属性 / 16 维边属性 / COO 面邻接）、`aag_rs::manufacturing::{ModelRegistry, InferenceRuntime, process_gnn}`、`cad_ir_consumer` 的 `triangle_cad_face_ids` / `source_face_from_occt`、`dfm::build_report_json`。
- 依赖方向：Drafton → AAG-rs、Drafton → DFM-rs；AAG-rs 不依赖 DFM-rs，DFM-rs 不依赖 AAG-rs，无循环依赖。

## 2. 第六阶段：AI 评估预测业务层（6.1–6.4）

### 6.1 任务调度与输入验证

`ai_run_evaluation` 统一完成：模型可用性检查（注册表 + 权重文件大小 + SHA-1）、CAD-IR 精确 B-Rep 检查、分析范围解析、几何图提取、按需加载 `process-gnn`、推理、面级结果映射（CAD-IR Face ID）与零件级派生汇总。
`InferenceRuntime` 负责按需加载、LRU 缓存（128 项）、取消令牌与失败隔离；失败任务只返回 `PredictionStatus::Failed / InvalidInput / Cancelled` 与 `failure_reason`，不产生任何数值。

### 6.2 四种分析模式

在“AI 评估设置”窗口或 `ai.mode` 选择：

| 模式 | 行为 |
|---|---|
| 纯 AI 预测 | 只运行 `process-gnn`，不触发 DFM。 |
| AI 与 DFM 并行分析 | 先运行 `dfm_run_analysis()`，再运行 AI，两类结果分别保留、由对照表汇总。 |
| 按需交叉验证 | 先运行 AI；有面级结果且 DFM 交叉验证开关打开时调用 `dfm_run_analysis()` 做确定性验证。 |
| 复用已有结果 | 已有 AI 结果且条件签名未变化时直接复用；不重复运行 DFM；条件变化时重新推理。 |

### 6.3 共享数据与缓存

- 复用 CAD-IR Document、精确 B-Rep（`ir_solids_by_geometry`，缺失时回退到 XDE 精确实体）、`ir_model_refs`、`ir_exact_geometries`、DFM 已有结果。
- 推理缓存键（AAG-rs `InferenceRuntime`）：`model_id / model_version / weights_version / task / entity ids / geometry_signature / context_signature / input_fingerprint`。
- `context_signature` 由制造工艺、制造方向、材料、设备、制造参数、DFM 交叉验证开关组成，条件变化会使缓存键变化，从而重新推理。
- 相同零件定义按 `geometry_id` 只评估一次，多个装配实例共享结果；`model_indices` 记录实例映射。

### 6.4 结果冲突处理

`ai_comparison_rows()` 按几何输出七种状态之一（同时用于结果窗口、属性栏和报告）：

| 状态 | 触发条件 |
|---|---|
| 未评估 (`not_evaluated`) | AI 与 DFM 均无该几何结果，或仅有 DFM 结果而 AI 未产生结果。 |
| AI预测 (`ai_prediction`) | 纯 AI 模式或未启用 DFM 交叉验证；仅保留 AI 预测。 |
| 不具备验证条件 (`not_verifiable`) | AI 有结果、DFM 尚无可对照结论（例如未运行 DFM）。 |
| 确定性验证通过 (`verified_pass`) | DFM 在 CNC 加工下无错误，但存在警告。 |
| 确定性验证不通过 (`verified_fail`) | DFM 在 CNC 加工下发现错误。 |
| AI与DFM结果一致 (`consistent`) | AI 给出机械加工步骤类别，DFM 在 CNC 加工下无错误、无警告。 |
| AI与DFM结果不一致 (`conflict`) | AI 类别均属机械加工步骤，但 DFM 当前按注塑/钣金/增材/熔模规则分析。 |

AI 结果与 DFM 结果分别保存在 `ai.results` 与 `dfm.results`，任何路径都不会用 AI 输出覆盖 DFM 确定性结果。

## 3. 第七阶段：AI 评估预测 Ribbon（7.1–7.7）

- Tab 顺序（`src/main.rs` 标签数组与分发分支）：`文件、视图、拓扑识别、加工识别、DFM 分析、工程图、AI 评估预测、帮助`。工程图从原第 5 位后移到帮助之前；`DRAFTON_RIBBON_TAB` 上限由 5 改为 7。原 DFM 分析 Tab 未改动功能结构。
- 功能组：
  - 综合评估：`开始评估`、`评估设置`
  - 制造工艺：`工艺推荐`、`面级工艺`、`工艺着色`
  - 制造可行性：`折弯评估`、`碰撞预测`、`展开评估`（禁用，模型隔离）
  - 制造性能：`CNC时间`、`增材时间`、`残余应力`、`铺粉风险`（禁用，模型隔离）
  - 结果管理：`评估结果`、`结果对比`、`清除高亮`、`导出报告`
- 图标：在 `paint_ribbon_face` 中为以上 16 个 caption 添加了与既有按钮一致的单色矢量图标（22px 框、1.7px 描边、`s = 1.1`、`✓` 前缀激活态）。
- 启用条件：
  - 无 CAD-IR 精确 B-Rep（未加载模型）时禁用“开始评估”，提示需经“导入”路线载入模型。
  - 权重目录缺失、大小或 SHA-1 不符时禁用“开始评估”，tooltip 给出模型状态与原因。
  - 无结果时禁用“工艺推荐 / 面级工艺 / 工艺着色 / 评估结果 / 导出报告”。
  - 制造可行性 / 制造性能按钮始终禁用并明确注明隔离原因；不产生模拟结果或随机数。
  - 未通过验证的模型不默认启用（当前仅 `process-gnn`，`VALIDATED = true` 且已披露精度）。
- 评估设置窗口：分析模式、分析范围（全部几何 / 选中模型所在几何）、制造工艺、制造方向、材料、设备、制造参数、模型注册表状态与选择、可行性/性能开关（禁用并注明隔离原因）、DFM 交叉验证开关。

## 4. 第八阶段：右侧属性栏与三维显示（8.1–8.3）

- 右侧属性栏新增可折叠“AI 评估预测”页面：
  - 综合评估：已完成任务、耗时、制造工艺候选、DFM 风险汇总、未评估项目（隔离任务清单）、模型适用条件。
  - 制造工艺：面级工艺分布与百分比、选中面工艺与 9 类概率、关联加工特征（来自 DFM 结果的 `features`）、结构树选中几何的分类面数。
  - 制造可行性：3 项均标注未评估及隔离原因，并显示 DFM 交叉验证结果。
  - 制造性能：4 项均标注未评估及隔离原因。
  - 预测详情：模型名称、模型版本、权重版本、输入条件、制造条件、预测单位、预测概率说明（未校准、不提供置信度）、推理耗时、适用范围、未评估原因。
- 三维显示：AI 着色独立保存于 `ai.triangle_colors`，开启时优先于 DFM 着色渲染，关闭或“清除高亮”恢复原始颜色；与 DFM 着色互不覆盖。映射先使用 `triangle_cad_face_ids`，若 CAD-IR 无 `triangle_face_map` 则回退为 `mesh.face_ids` + `source_face_from_occt` 反查 CAD-IR Face ID。
- 双向交互：结果窗口面表点击选中面；三维点击面时 `ai_sync_pick()` 将视口面反查为 CAD-IR Face ID 并在属性栏显示该面工艺与概率；结构树选中模型后在属性栏显示对应几何结果。
- 限制：未实现“点击加工特征列表高亮关联面”（只展示选中面的关联加工特征）；三维着色在深色背景上使用固定 9 类配色，未提供可编辑色表。

## 5. 第九阶段：AI 评估报告及结果对比（9.1–9.2）

- `ai_export_report(path)`：`schema = drafton.ai.evaluation.v1`，包含模型信息（id、版本、权重 SHA-1、训练协议、精度说明、适用范围）、评估信息（模式、范围、制造条件、条件签名、状态、耗时）、汇总（几何数、面数、9 类面分布、零件级候选、DFM 几何数）、逐几何面级概率与派生汇总、交叉验证状态表、历次评估快照、未评估/隔离任务清单。
- `ai_export_combined_report(path)`：`schema = drafton.manufacturing-analysis.v1`，分节包含 AI 报告与 DFM 报告（调用 `dfm::build_report_json`），按需合并，二者互不覆盖。
- 结果窗口“结果对比”页：七状态对照表 + 历次评估快照（最多保留最近 8 次，记录模式、条件、权重版本、耗时、几何/面数与零件级推荐），可在同一进程中比较不同制造条件的结果，并注明不同工艺条件下不做无条件排名。
- 限制：未嵌入三维工艺分布截图；不同权重版本对比当前只有同一权重版本（`process-gnn` 单一版本）；历史快照仅内存保存，不落盘。

## 6. 第十阶段：验证与 Windows 发布（10.1–10.7）

- AAG-rs 回归：`cargo test -p aag-rs --offline` 全部通过（原版 AAGNet 检查点相关 ignored 用例保持 ignored；manufacturing 模块 9 个单测、一致性测试 3 项、原版模块测试均通过）。
- 制造工艺精度：测试集 48 零件 / 1312 面，面级准确率 0.4367、macro-F1 0.2826（多数类基线 0.399），Per-class 指标与混淆矩阵见 `assets/process_gnn/metrics.json`。softmax 未校准，不作为置信度。
- VIRL / BenDFM：按阶段四/五记录隔离，未进行精度验证（无权重/数据集不可得），不输出任何预测值。
- Rust 迁移一致性：`process_gnn_parity` 3 项通过，Rust 与 Python 参考前向 logits/probs 最大误差 < 5e-4 且 argmax 一致。
- Drafton 端到端：
  - `drafton --ai-report test_cube.step out.json`（7 面）与 `101.step`（25 面）成功：面级结果映射正确、耗时 19–52 ms（Release/Debug）。
  - `drafton --dfm-report test_cube.step out.json` 无回归（1 几何 / 7 面 / 0 错误）。
  - `cargo test --bin drafton dfm::` 4 项通过；`cargo test --bin drafton` 163 通过、7 失败，失败项均为既有 OCCT/拓扑参照测试（`step_upstream` identity reference、`topology::brep_aag`、`legacy_quiddity`），本批未修改这些模块，与 AI 功能无关。
  - `cargo test -p occt-topology --offline` 通过。
- Windows 发布：
  - `cargo build --release --offline --bin drafton` 成功，产物 `drafton-target/release/drafton.exe`。
  - 权重部署于 `<exe 目录>/assets/process_gnn/{weights.safetensors,metrics.json}`，运行时校验文件大小 195,476 字节与 SHA-1 `914d8685107c0d3be57c6b73dfe5db2d56cd8e7e`。
  - 在非源码工作目录、未设置环境变量运行 Release `drafton.exe --ai-report ...` 成功，验证无 Python 生产运行时依赖。
- 未完成项：Windows/Linux CI 配置更新（当前 Drafton/AAG-rs 本地目录不是 Git 仓库，无 CI 工作流可改）；AAG-rs 原版权重（`AAGNET_CHECKPOINT`）端到端识别测试需外部 checkpoint，本地默认未启用；大装配体压力测试未做。

## 7. 已知边界与诚实声明

1. `process-gnn` 为在开源生成器合成数据上**新建并训练**的基线模型，非上游原版权重；精度有限并已在 UI、报告与文档中标注。
2. VIRL 四项、BenDFM/BenDFM-U 三项全部隔离，不显示任何数值或风险云图。
3. 多实体几何、非 B-Rep 几何被跳过并在结果窗口与报告中列出提示；面级映射要求工艺图面数与 `CAD-IR BRepTopology.faces` 一致，不一致时拒绝映射 Face 身份。
4. 报告不含三维截图；结果对比不落盘历史；制造条件字段为用户输入的自由文本，不参与模型数值计算，只影响报告与缓存条件签名。
