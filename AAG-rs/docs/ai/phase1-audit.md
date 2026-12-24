# 阶段一审计报告：外部模型与现有接口

审计时间：2026-12-23。审计对象为 `D:\navifuse\yl` 下三个压缩包及本机 AAG-rs / DFM-rs / Drafton 工作区。
本报告只记录实际验证到的事实；未验证的能力不列为可用。

## 1. 外部资源来源与许可证

| 项目 | 压缩包 SHA-256 | 许可证 | 是否含权重 | 是否含网络代码 | 是否含训练数据 |
|---|---|---|---|---|---|
| 制造工艺选择 GNN | `a5053e01…e7a7` | Apache-2.0 | 否 | **否**（仅数据集生成器与图工具） | 仅 1 个示例零件（`data/1.*`） |
| VIRL | `30effcadd26c…578` | MITNC-1.0（MIT + No CLAUDE 排除条款） | **否** | 是（`pretrain.py` / `few_shot_exp.py`） | 否，数据在 CMU Box |
| BenDFM | `78b418f68256…d48` | MIT | **否** | 是（UV-Net、PointNeXt 训练脚本） | 仅 5 个示例零件（`example_files/0..4`） |

解压位置：`D:\navifuse\yl-extract\`。

## 2. 逐项目审计

### 2.1 制造工艺选择 GNN

- 仓库实际内容：`main.py` 随机生成毛坯（圆柱/长方体）+ 6–9 个加工特征（`Features/*.py`，CadQuery 建模），
  输出 `STEP / Label / Feature / PMI / Graph` 五类文件。`README.md` 明确说明其用途为“生成带面级制造工艺标签的合成数据集”。
- **不存在任何 `nn.Module`、训练脚本、优化器或权重文件**；全部 `.py` 中出现 `torch` 的位置仅用于图数据张量化（`graph_utils/Step_Conversion.py`、`crosscheck.py`）。
- 面级标签（`utils/Label.py`，`Label/N.xlsx`）共 9 个导出类别（id 1..9）：Rough Turning、Rough Milling、Drilling、
  Finish Turning、Finish Milling、Drilling & Reaming、Turning & Grinding、Milling & Grinding、Drilling & Grinding；
  id 0 Stock 在导出前移除。
- 图格式（`Graph/N.json`）：`Geom Face Attributes`（10 维：表面类型映射、质心在实体内外分类、缩放质心 xyz、法向 xyz、UV 长宽比、面积）、
  `Geom Edge Attributes`（15 维：凹凸性、曲线类型映射、闭合标志、缩放中点 xyz、切向 xyz、首点 xyz、末点 xyz、弧长）、
  `Geom Face Adj. Matrix`（2×E COO 面邻接）；另有 PMI 图与逐面网格。
- 结论：**无原版网络架构、无原版权重、无原版训练/推理输出可供对照**。任务书要求的“复现原版图神经网络并验证原版权重”
  在本仓库无法执行。按“无任务权重时进行必要训练”的授权，第三阶段新建并训练了面级图神经网络，详见
  `phase3-process-gnn.md`；该模型在注册表中标注为新训练模型，不冒充原版输出。

### 2.2 VIRL

- 仓库内容：`pretrain.py`（BRep 图 + 体积 SDF 自监督预训练）、`few_shot_exp.py`（4 个下游任务线性探测/微调/LoRA）、5 个 YAML 配置、预训练划分 `pretrain.json`。
- 架构：`BRepFaceEncoder`（`v_in: 3`、`e_in: 15`、`l_in: 10`、`f_in: 17`，三层 `BipartiteResMRConv` 与 `LinearBlock`，输出 code 64，
  hidden 1024）依赖外部仓库 `deGravity/automate` 的 `sbgcn`；输入 BRep 图来自外部仓库 `deGravity/hybridbrep`，两者均未随包提供。
- 下游头：`BRepVolRegress`（`Linear(code_size(+TDI) → 64) → Sigmoid → Linear(64 → 1)`，取绝对值；面级 code 做逐零件 max pooling）。
  四个任务均为**标量回归**：CNC 总加工时间、增材总打印时间、最大残余应力（von Mises）、最大刮刀干涉百分比（recoat/interfere）。
  配置中的 `partial: lin` 表示只训练回归头；**上游从未发布任务头权重**，任务头必须使用各任务仿真标签训练获得。
- 权重与数据可用性（实测）：
  - 压缩包内无 `.pt/.pth/.ckpt` 文件。
  - 预训练权重链接 `https://cmu.box.com/s/z6epaqddi81frp932zfcm9aav1arsa1d` 301 跳转至 `cmu.app.box.com` 后，本机代理返回 `HTTP 502`（`CONNECT` 失败）；重试结果相同。
  - 四个任务的仿真标签、BRep 图、SDF、range/TDI 文件均在 CMU Box 共享链接，同样无法访问。
  - 本机无 PyTorch / PyG / DGL 预装环境，`automate` 与 `hybridbrep` 源码未获取。
- 结论：基础预训练权重不可达，且下游任务头权重不存在。**四项任务（CNC 时间、增材时间、残余应力、铺粉碰撞）全部隔离**，
  注册表中以 `TaskHeadNotTrained` 缺口登记，模型不可用、按钮禁用、不输出任何数值。

### 2.3 BenDFM / BenDFM-U

- 仓库内容：数据集说明、`benchmark/input_transformation`（STEP→点云/UV 网格 DGL 图）、`benchmark/models/uvnet`（UV-Net 实现，266+373 行）、
  `benchmark/train/uvnet.py` / `pointnext.py`、5 个示例零件（含 `0_labels.json`、`0_sequence.json`、`0.stp`、`0_unfolded.stp`）。
- 标签（`docs/file_types.md` 与实际 `example_files/0_labels.json` 一致）：
  - `y_tool_collision`：任一折弯与凸模/凹模碰撞则为 1，否则 0（折弯工艺碰撞目标）；
  - `y_unfolding_collision`：展开后自相交则为 1（展开重叠目标，BenDFM-U 子集 50/50 平衡）；
  - `num_punch_collisions` / `num_die_collisions`：碰撞次数；逐折弯 `sequence.json` 中另有 `collision_self / collision_punch / collision_die`；
  - **不存在独立命名的“折弯可行性”标签**：可行性需由 `y_tool_collision == 0` 派生（本仓库不伪造原版标签，若训练将以 `y_tool_collision` 明确标注为派生）。
- 权重与数据可用性（实测）：
  - 压缩包内无任何权重；上游只提供训练脚本，**无公开预训练权重**。
  - 数据集 Zenodo 记录 `18622958` 只有一个文件 `data.tar.gz`，大小 **3,136,781,782 字节**；实测 25 秒下载 1.36 MB（约 54.5 KB/s），全量约需 16 小时，本次开发窗口不获取。
  - 训练需 PyTorch Lightning、DGL、torchmetrics 等（本机未预装）。
- 结论：折弯可行性、折弯碰撞、展开重叠三项任务**隔离**，注册表以 `DatasetUnavailable` 登记，按钮禁用，不输出置信度或概率。

## 3. 本机现有接口审计（可复用能力）

| 现有能力 | 位置 | 新增 AI 模块复用方式 |
|---|---|---|
| AAGNet 推理（语义/实例/底面） | `AAG-rs/src/{model,graph,features}.rs` | 保持原样不改动；新增 `manufacturing` 模块与其并列。 |
| `.pth` / safetensors 读取、Candle CPU F32 | `AAG-rs/src/model.rs` | 新模型统一使用 `candle_core::safetensors::load`；不引入 Python 运行时。 |
| 统一模型清单与权重校验 | `AAG-rs/assets/model-manifest.json` | 新增 `ModelRegistry` 做按需探测与 SHA-1 校验。 |
| Ribbon 页签与 `ribbon_group/ribbon_button/paint_ribbon_face` | `Drafton/src/main.rs` | 新增 AI 页签沿用同一按钮与矢量图标体系。 |
| DFM 状态、几何访问、缓存与着色管线 | `Drafton/src/dfm.rs` | AI 模块复用 `DfmBrep`/`exact_geometries`/`solids_by_geometry` 构建面图；着色复用 `build_model_vertices` 的颜色覆盖参数。 |
| DFM 报告框架 | `Drafton/src/dfm.rs::build_report_json` | AI 报告独立生成，并支持合并为综合制造分析报告。 |
| DFM-rs 确定性分析与规则 | `../DFM-rs` | 仅按需交叉验证调用，不修改 DFM-rs；AAG-rs 不依赖 DFM-rs。 |
| Quiddity 加工特征缓存 | `Drafton/src/machining` / `dfm.rs::manufacturing_features_from_recognized` | 用于加工特征与工艺关联展示。 |
| CAD-IR 精确拓扑 / OCCT 实体 | `cad-ir`、`cadrum`、`Drafton/src/dfm.rs` | 面属性、邻接、边属性从精确几何提取。 |

## 4. 功能迁移及复用矩阵

| 任务 | 上游能力 | 本仓库决策 | 状态 |
|---|---|---|---|
| 面级制造工艺分类 | 仅数据生成器 + 图格式 | 新建 Rust/Candle 面级 GNN + 离线训练 | 见 `phase3-process-gnn.md` |
| CNC 加工时间 | 代码 + 无任务头权重；基础权重/数据不可达 | 隔离（注册表 + 禁用 + 明确失败原因） | 阻塞：外部资源不可达 |
| 增材制造时间 | 同上 | 隔离 | 阻塞：外部资源不可达 |
| 残余应力 | 同上 | 隔离 | 阻塞：外部资源不可达 |
| 铺粉碰撞 | 同上 | 隔离 | 阻塞：外部资源不可达 |
| 钣金折弯可行性 | 训练脚本；无权重；数据 3.1 GB | 隔离 | 阻塞：数据集未获取 |
| 钣金折弯碰撞 | 同上（`y_tool_collision`） | 隔离 | 阻塞：数据集未获取 |
| 钣金展开重叠 | 同上（`y_unfolding_collision`） | 隔离 | 阻塞：数据集未获取 |

## 5. 需要重新训练的任务清单

1. 面级制造工艺分类 GNN：上游无网络与权重 → **已新建并训练**（数据来自上游生成器）。
2. VIRL 四项任务头：即使取得基础预训练权重，仍需按上游流程在 Box 任务标签上训练头 → 阻塞于 Box 不可达。
3. BenDFM 三项任务：需下载 Zenodo 数据集并训练 UV-Net 头 → 阻塞于下载速度与时间窗口。

## 6. 原版模型运行报告

- 制造工艺选择 GNN：无可运行的原版模型（仓库无模型代码）。
- VIRL：无权重、无 `automate`/`hybridbrep`、无 PyTorch/PyG 环境，未运行。
- BenDFM：无权重、无数据集、无 Lightning/DGL 环境，未运行；仅核对示例标签字段与训练脚本参数。

以上未运行项不得在后续报告中表述为“原版验证通过”。
