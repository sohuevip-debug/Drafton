# STEP 第一阶段：原版引擎接入验收

当前主线不再以自研识别器为目标。STEP/XDE 导入及显示保持 OCCT；Haecceity 0.7.3 原版 STEP Part 直接供 Quiddity 0.7.3 使用。Face/Edge 独立对应后才发布结果。下文旧“原生特征”数据与指标是迁移前历史记录，不是新引擎验收成绩。

```powershell
cargo test --locked --release --bin drafton step_upstream::tests -- --nocapture
drafton.exe --evaluate-batch tools/evaluation/manifests/smoke.json results/step-stage1
```

- 测试使用 OCCT 生成并重新读取 STEP，同时以 Haecceity 读取同一文件。覆盖长方体、周期缝圆柱、布尔贯通孔、扰乱源拓扑顺序、篡改面 ID、漏掉特征和篡改原始记录。
- `original_inventory_parity_verified` 只表示原版 Evidence 的加工特征和辅助记录、参数、面与边索引/ID 未丢失或改变；不代表给定真实模型的识别率达到 100%。
- `step_source_identity` 为 Haecceity 原版索引顺序与 CAD-IR/OCCT TopologyId 对应表，源身份由 STEP 实体号及放置实例共同组成；inventory 保留原版索引、映射 IDs、拓扑列表及辅助记录。
- 数据集准确率仍须独立标签映射和逐类 Precision/Recall/F1/面 IoU；拒绝、未映射或导入失败样本必须单列并计入覆盖率。不能将原版自身漏识别误认为接口问题，也不能通过放宽身份校验提高覆盖率。
- 装配适配：XDE 定义局部几何与 Haecceity 原版 product definition 通过无序实例放置矩阵集合、实体数量及独立 Face/Edge 证据共同校验。定义/实体绑定必须一对一；相同几何但不同放置可区分，完全重合且证据不足仍拒绝。旧 GUI 已加载的文档应重新打开 STEP 取得新证据。
- 新增装配重复实例、独立同形零件、错误放置/所有者及 inch STEP 原版识别回归用例。尚未运行，不是验收成绩。
- `drafton.exe --audit-aag batch.json fresh-audit.json` 遍历 STEP/XDE 全部定义及其中实体（区别于单体标签评测入口），独立输出 `step_definition_placements_verified`、`step_machining_complete`、`topology_mapped`、`recognition_failed_cases`。识别失败不会再因结构通过而返回成功。真实精度须另行标签比对。
- 面身份对照新增原版曲线求值与边界候选约束；面积/重心相同的 Face 不再仅以几何矩判定。仍需最终 Face/Edge 一一对应和邻接校验，未降低容差门槛。新增截锥及环面测试（待运行）。
- 球面/圆锥原版极点边界：仅当 OCCT v4 快照明确标记 BRep_Tool::Degenerated、单顶点、独立面归属、Haecceity 原版表面奇异参数及真实边界顶点一致，才保留 OCCT 专有极点边。该边不进入原版识别或 HLR 曲线索引，不伪造 STEP 实体号；`step_source_identity.native_only_pole_edges` 单独报告，`original_step_edge_bijection` 如实为 false。其他 seam/实体计数漂移仍拒绝。球面、锥尖及错误证据测试新加入，尚未验收。
- 此阶段尚未验收其他复杂曲面退化边、周期 NURBS、真实多层装配及完整语料；未验证的输入必须报告失败原因而非猜测映射。

--- 

# 原生特征评估（第一阶段）

从右侧原生特征实例菜单导出 inventory.json。评估工具仅依赖 Python 3 标准库。

```sh
python tools/evaluation/evaluate_features.py manifest.json --mode primary --iou 0.5 --output report.json
python -m unittest discover -s tools/evaluation -p "test_*.py"
```

manifest.json 示例：
```json
{"class_map":{"native_bore_wall":"hole"},"cases":[{"inventory":"inventory.json","truth":"truth.json","alignment":"alignment.json"}]}
```

truth.json 示例（人工标注或由数据集转换）：
```json
{"schema":"drafton.feature-truth.v1","case_id":"sample01","face_ids":[0,1,2],"instances":[{"id":0,"family":"hole","faces":[0,1]}]}
```

alignment.json 示例：
```json
{"schema":"drafton.face-alignment.v1","case_id":"sample01","geometry_id":1,"pairs":[[10,0],[20,1],[30,2]]}
```

以上数字仅为示例，必须与实际导出、真实标签和独立核对后的面映射一致。所有面（含背景）必须一一对应。禁止假设 CAD-IR source_index 等于数据集 STEP 面索引。已支持 MFInstSeg 原始标注转换、Rust 批量 STEP 识别及独立签名几何对齐。class_map 由实际标签语义确定，不预设孔壁等于任意数据集孔类；未映射预测计入独立类别及 FP。

raw 统计全部实例，primary 只统计无冲突、非局部、独立几何候选；排除数量单独记录。匹配使用同类面集合 IoU 阈值和最大基数一对一匹配（确定性 IoU 优先遍历，非全局最大 IoU 权重）。报告实例 TP/FP/FN、Precision/Recall/F1、逐类面集合 IoU、匹配及误漏识别的面 ID，跨模型总体指标按实例微平均。空分母为 null。默认拒绝未完成搜索的库存；显式 override 只用于诊断，不作为验收。底面及语义标签完整时另报底面 IoU、Precision/Recall/F1、准确率和语义混淆矩阵；并非官方 MFInstSeg 全套指标。

## MFInstSeg 原始标签转换

```sh
python tools/evaluation/convert_mfinstseg.py dataset/labels/sample01.json --output truth.json
```

依据 AAGNet 原始数据格式（[生成器](https://github.com/whjdark/AAGNet/blob/main/dataset/feature_creation.py)、[读取器](https://github.com/yjc-hust/AAGNet/blob/main/dataloader/mfinstseg.py)），输入为单样本外层数组，包含 seg、inst、bottom。原始类别 0–23 为加工特征，24 为 stock。转换器保留原始数字类别为 mfinstseg:00 到 mfinstseg:23，不使用 tiny 重编号；严格拒绝非对称/非传递实例矩阵、跨类别实例、缺失面和 stock 底面。异常样本须独立记录，不能静默删除后汇报整集准确率。类映射须结合几何参数与实际标签语义验证，不自动把所有孔壁映射到贯通孔。仍须独立核对面映射。语义评分不使用真值解决预测冲突；未认领面视为 stock。未映射类继续计入错误。底面指标按所有预测实例的底面集合统计，未匹配实例不豁免。

## Rust 无界面批量识别

```sh
cargo run --release --bin drafton -- --evaluate-batch batch.json output
```

输入 `{"cases":[{"case_id":"sample01","path":"models/sample01.step"}]}`。输出每个样本的 inventory JSON 与 batch-report.json；失败保留记录并返回非零退出码。与 GUI 共用原生识别管线，不初始化 wgpu 或投影，不生成显示网格。

### 三格式回归测试集

`tools/evaluation/manifests/` 提供三层清单：

| 层级 | 文件 | 用途 |
| --- | --- | --- |
| smoke | `smoke.json` | 5 个代表性用例（2 STEP、2 SolidWorks、1 Inventor），快速验证核心链路 |
| extended | `extended.json` | 18 个用例，覆盖三格式典型零件及失败边界 |
| full | `full.json` | rvm 语料库全部 568 个 STEP/STP/IPT/IAM/SLDPRT/SLDASM 文件 |

```sh
python tools/evaluation/generate_full_manifest.py --rvm D:/navifuse/rvm \
  --output tools/evaluation/manifests/full.json \
  --manifest-dir D:/navifuse/Drafton/tools/evaluation/manifests
drafton.exe --evaluate-batch tools/evaluation/manifests/smoke.json results/smoke
```

`--evaluate-batch` 要求输出目录为空，避免上一轮 inventory 与本轮结果混淆。`batch-report.json` 中 `complete` 只表示各识别搜索完整结束；`evidence_tier` 区分 `occt-native` 与 `ir-topology`，两者不可混同。

验收门槛：STEP 必须保持 Face/Edge 原生身份双射与单一实体；Inventor/SolidWorks 必须通过 AAG 严格拓扑校验（无 InvalidShell、无方向冲突），且 dihedral 分类覆盖全部边。源文件无实体 BODY、STEP 多实体属于数据/入口边界，应单独记录而不是计入识别失败。

方向语义：coedge sense 已经是面相对方向，校验时不得再次与 face orientation 复合，否则只对 Reversed 面造成假冲突。圆弧只有在源数据保留 x_axis 相位时，才能由 trim 参数窗口恢复端点；否则 fail-closed，不用任意局部坐标系制造错误特征。

当前 extended 回归（18 例）中 13 例完成识别：STEP 原生实例 48/180/3 未回退；SolidWorks 3/7/15/43/82 例实例；Inventor 1/2/4/8 例实例。其余 5 例属于数据/入口边界而非识别失败：4 个 STEP 身份校验失败或是多实体装配，1 个 SolidWorks 源文件无实体 BODY。

full 回归（568 例）结果：472 例完成识别（Inventor 390、SolidWorks 79、STEP 3），共导出 6,492 个特征实例；96 例未完成，按原因分为无解析 B-Rep/仅网格 44、严格拓扑 fail-closed 31、导入失败 8、STEP 身份校验或多实体 8、STEP 数据无效 4、空 B-Rep 1。批量入口目前对 STEP 限定单一可验证实体，装配与身份不匹配的样本需要在导入层单独处理，不能通过放宽 OCCT 原生双射来"通过"。

### 支持的输入格式（STEP / Inventor / SolidWorks）

`path` 是格式中立字段（旧清单的 `step` 字段继续兼容）。按扩展名分派：

- **STEP**（`.step`/`.stp`）：走 OCCT STEP/XDE，保留单一闭合实体、Face/Edge 原生身份双射与逐边 OCCT 邻接证据。export 标注 `evidence_tier: "occt-native"`、`source_native_face_bijection: true`，并附 `step_face_signatures`。
- **Inventor**（`.ipt`/`.iam`）、**SolidWorks**（`.sldprt`/`.sldasm`）及其他 cad-IR 格式：经 `cad_ir::formats::import_document` 导入，从 kernel-neutral 解析 B-Rep 建 AAG；凸/凹/相切 dihedral 由 legacy Quiddity 桥接从 B-Rep 自身分类（`DihedralSource::Legacy`），不使用也不伪造 OCCT 身份。export 标注 `evidence_tier: "ir-topology"`、`source_native_face_bijection: false`，`complete` 表示各搜索是否完整结束（与 OCCT 证据等级无关）。每个 case 取文档中第一个可复用 B-Rep 几何定义（按 GeometryId 升序），`geometry_count` 记录总数。

非 STEP 路径的圆柱面证据来自 `cad-IR-neutral` 生产者：从解析 B-Rep 的圆柱载体与同轴圆边界恢复直径、轴向跨度和轴线，按面方向区分孔壁/轴壁。由于没有 OCCT 材料侧采样，`bore_kind` 固定为 `unresolved`，不发布盲孔/通孔结论；证据等级仍是 `ir-topology`，不可当作 OCCT 原生证据。圆弧只有在源文件保留 x_axis 相位时才由 trim 参数恢复端点，否则 fail-closed。

非 STEP 路径不产出 STEP 原生面签名，因此 `face_signatures` 数据集标签面对齐目前仅适用于 STEP；对非 STEP case 提供该字段会得到明确错误。除此之外，两种格式的 inventory schema 完全一致，评测工具无需区分。

首批 STEP 快照仍以单一有效闭合实体、单壳和可验证拓扑为安全边界；保留源线框和真实边使用，按面积、重心、面边关联及端点范围校验双射。AAG 已开始保留有理/非有理 B-spline 曲面的阶数、控制点网格规模、参数域、周期性与 rational 标志，并验证 B-spline 曲线的有效参数域；退化边独立标记且不作为有效解析曲线证据。复杂周期样条、退化边周边的加工语义仍需真实样本回归，不能据此宣称全部 NURBS 已完成。此双射并非 MFInstSeg 标签的 STEP 面遍历编号；仍需独立标签面映射。

快照为识别专用 CAD-IR 拓扑子集，尚未恢复完整 p-curve/NURBS 基础及 STEP 实体号，不作为通用 CAD 导入。导出 `step_face_signatures` 供独立标签对齐核验；`dataset_face_alignment_verified` 仅在下述独立参考映射成功时为 true，不能将快照编号直接当作 MFInstSeg 面编号。

### 标签面独立签名对齐（Rust）
批量 case 可额外提供 `"face_signatures":"reference.json"`。参考文件必须由数据集原始标签遍历顺序独立提取（不可从 Drafton 快照顺序伪造）：
```json
{"schema":"drafton.label-face-signatures.v1","case_id":"sample01","units":"mm","faces":[{"face_id":0,"area_mm2":4,"center_mm":[1,2,3],"surface_kind":"plane","edge_count":4,"neighbours":[[1,1]]},{"face_id":1,"area_mm2":4,"center_mm":[2,2,3],"surface_kind":"plane","edge_count":4,"neighbours":[[0,1]]}]}
```
示例数值仅展示格式。neighbours 是 [标签面编号,共享边数]；包含全部面（包括背景面），编号从 0 连续。严格按几何签名及共享边邻接进行候选消解；对称歧义、缺失或超限一律拒绝，不使用类别或底面答案。成功输出 sample01.alignment.json；失败写入报告且返回非零退出码。已提供生成器侧独立签名采集辅助函数，尚未完成真实数据集回归。

### 可复现的生成器闭环与整批评测

生成器补丁针对 AAGNet `dataset/main.py` 当前上游版本（导入区和 `generate_shape()` 保存段按源文件上下文匹配）。先在 AAGNet 仓库根目录执行：

```sh
cp /path/to/Drafton/tools/evaluation/capture_mfinstseg_signatures.py dataset/
git apply --check /path/to/Drafton/tools/evaluation/patches/aagnet-generator-signatures.patch
git apply /path/to/Drafton/tools/evaluation/patches/aagnet-generator-signatures.patch
```

补丁会：
- 在生成器中对同一个 `faces_list` 采集标签面独立几何签名；
- 为每个计划样本保留 STEP、标签和签名 sidecar 三件套；
- 写出包含全部计划 case（包括最终生成失败样本）的 `generation-plan.json`；
- 固定批次随机种子，并按 case_id 为每个样本独立设种；允许配置 pilot 样本量、数据目录和 worker 数；
- 拒绝非空输出目录，避免旧文件混入本轮结果。

Windows PowerShell 推荐使用 Drafton 提供的执行器，在已经安装 AAGNet/PythonOCC 依赖的 Python 环境中运行（Python 工具不进入 Drafton Rust 编译）：

```powershell
# AAGNetRoot 指向 whjdark/AAGNet 的本地仓库根目录；
# DatasetDir 必须是一个新的空目录。
.\tools\evaluation\run_mfinstseg_generator.ps1 `
  -AAGNetRoot "D:\src\AAGNet" `
  -DatasetDir "D:\cad-data\mfinstseg-pilot-100" `
  -DatasetScale large -NumSamples 100 -NumWorkers 1 -Seed 20261218
```

执行器会检查 AAGNet 源码是否匹配补丁，安装签名采集辅助模块并应用补丁，然后调用原始 `dataset/main.py`。生成后逐样本核对 STEP、标签、签名三件套，并调用 `prepare_mfinstseg_batch.py` 生成真值及 manifest。缺失样本仍保留在计划和覆盖率报告中。执行器不会自动触发 Drafton CI，也不会自动启动昂贵的 Rust 批量识别；后续命令由生成摘要给出。

如需手动执行，也可设置环境变量后直接运行 `python dataset/main.py`。

完成生成后，在 Drafton 仓库中准备真值与评测清单：

```sh
python tools/evaluation/prepare_mfinstseg_batch.py /path/to/AAGNet/data/pilot
cargo run --release --bin drafton -- --evaluate-batch /path/to/AAGNet/data/pilot/generation-plan.json /path/to/AAGNet/data/pilot/results
python tools/evaluation/evaluate_features.py /path/to/AAGNet/data/pilot/evaluation-manifest.json --batch-report /path/to/AAGNet/data/pilot/results/batch-report.json --output /path/to/AAGNet/data/pilot/results/metrics.json
```

`prepare_mfinstseg_batch.py` 会转换所有有效原始标签，并逐样本验证 STEP、标签、签名三件套：签名 schema/case_id/单位、连续面编号、面数、有限面积与重心、边数及对称邻接关系均须通过。缺失或格式错误的标签、STEP 或签名不会从计划中删除，而是在准备报告中分别列出；`complete_triplets` 只统计三件套均存在且标签/签名结构验证通过的样本。先用空 `class_map` 做端到端结构与面映射验证时，语义类别不会被自动猜测；正式准确率回归前，必须依据 MFInstSeg 类别定义和实际几何语义建立 `native_family -> mfinstseg:NN` 映射，并通过 `--class-map mapping.json` 提供。不要为了提高分数把未知类别强行映射。

建议先用 100 个样本验证完整闭环，确认计划数、生成成功数、签名数、对齐成功数和评分覆盖率一致后，再扩大到 1,000 个及完整数据规模。每轮使用新的空输出目录；保存 generation-plan、batch-report、metrics 和失败清单作为同一轮验收证据。
## 100 个真实样本：第一道数据完整性门槛

第一轮固定为 100 个计划样本；未通过前不得扩大到 1,000 个。运行 `run_mfinstseg_generator.ps1 -NumSamples 100`，生成后先检查 `preparation-report.json`：`complete_triplets` 必须为 100，`complete_triplet_rate` 必须为 1.0。三件套指同一 case_id 的非空 STEP、有效原始标签和由原始 `faces_list` 采集且通过结构校验的独立签名 sidecar。失败样本留在 generation-plan 分母内。

Rust 批量评测后运行 `evaluate_features.py`，报告分别给出：
- `coverage.face_mapping_success_cases / planned_cases`：样本级独立面映射成功率；
- `coverage.label_faces_mapped / label_faces_total`：面级映射覆盖率；
- `coverage.face_mapping_full_coverage`：100 个样本均有可计数面数，且每个样本都完成全量一一映射；
- `coverage.mapping_failures`：面映射失败样本及原因；
- `coverage.failed_cases`：无法完成识别评分的样本。识别器尚未完整不应抹掉已成功的独立面映射证据。

`acceptance_ready` 只在计划数恰好 100、三件套 100/100、样本级映射 100/100、面级映射 100% 且没有未知面数时为 true。该门槛只验收数据与映射完整性，不代表特征识别准确率达标；Precision/Recall/F1 等准确率仍单独报告。只有该门槛通过，才允许启动 1,000 样本阶段。

### 签名采集约束

签名必须在 AAGNet `generate_shape()` 中由原始 `faces_list` 直接采集；不要从导出的 STEP 或 Drafton 的面遍历顺序反向生成标签签名。推荐使用上方补丁一次性接入，确保 STEP、原始标签与 sidecar 来自同一次生成。该辅助模块只运行于 AAGNet 的 PythonOCC 生成环境，不进入 Drafton Rust 编译或运行时依赖。

### 联合验证与逐类汇总

MFInstSeg 评分必须使用本版 Rust 批量入口生成的 inventory 与对应 alignment：inventory 内的 dataset_face_alignment_verified 必须为 true，内嵌 dataset_face_alignment 必须与独立 alignment 文件完全一致，case_id 必须与真值一致。仅提供一个编号双射不足以验收。旧版库存须重新导出；普通人工标注评分仍可使用独立人工核对的映射。batch_case_complete 为 false 时默认拒绝，--allow-incomplete 仅用于诊断，不能绕过 MFInstSeg 对齐核验。

总报告新增 per_class：按类别跨样本累加 TP/FP/FN、面交集/并集，计算微平均 Precision/Recall/F1 和面 IoU；represented_cases 为该类在预测或真值中出现的样本数，evaluated_cases 为实际评分样本总数。此总数不是原始数据集覆盖率；完整数据集验收必须另行核对批量报告中的全部计划样本及失败样本，不得只选成功库存。

### 整批覆盖率验收

使用原始 Rust 批量输入计划（不可删掉失败样本）及转换后的 truth 目录，评分 manifest 示例：

```json
{"batch_plan":"batch.json","truth_dir":"truth","class_map":{}}
```

```sh
python tools/evaluation/evaluate_features.py manifest.json --batch-report output/batch-report.json --output report.json
```

truth 文件名为 <case_id>.json。class_map 需按实际类别语义填写。报告 coverage 保留计划数、实际评分数、失败数、覆盖率及失败原因；不完整覆盖返回非零退出码，仍保存部分评分供诊断。acceptance_ready 仅表示整批数据已具备评分覆盖条件，不意味着准确率达到某个阈值；也不证明输入计划覆盖整个原始数据集。
