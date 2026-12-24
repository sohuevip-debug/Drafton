# Drafton AI 制造评估预测系统 — 开发状态

基线：`sohuevip-debug/Drafton@main` 2715a85；第一轮提交 30bc823 / 81bf934 / 52ef469 / 19ec210；第二轮提交 28b8986（TASK-39/40）、4b37108（TASK-42/43）、98b6d09（TASK-41/44）；DFM-rs 本地提交 da7b7d8、a0b6abe（无远端）（2026-12-24）。

## 第一轮（TASK-01 ~ TASK-12，阶段一 + 阶段二）

### 本轮完成

| 任务编号 | 实际修改 | 测试结果 | Commit |
|---|---|---|---|
| TASK-01 | 审计 CAD→IR→Snapshot→OCCT Recovery→Face Identity→AAG→DFM/AI 调用链；定位 DFM 无 XDE 回退与 `step_snapshot` 未携带 `brep_bin` | 诊断日志 `diag/cabinet3-debug.log`、`diag/w00011870-debug.log` | 30bc823 |
| TASK-02 | 新增 `src/exact_geometry.rs::ExactGeometryBundle`，统一 CAD-IR `brep_bin` 正式恢复 + XDE 受控回退、身份映射、能力评估、来源统计；`main.rs` 中 AI/DFM/AAG 共享该 bundle | `exact_geometry::` 单元测试通过 | 30bc823 |
| TASK-03 | `src/step_ir_import.rs` 将 XDE 已读入内存的 OCCT 精确实体序列化为 `occt.brep/brep_bin` 挂到 CAD-IR 几何；开放壳保留为精确几何而非显示网格 | Cabinet 3 33/41 CAD-IR 正式恢复、W00011870 1/8 正式恢复；其余经 XDE 受控回退 | 30bc823 |
| TASK-04 | `ExactGeometryBundle` 输出逐几何能力集（精确实体/面身份/距离/干涉等）与缺口；DFM 报告新增 `exact_geometry` 分节（区分 `cad_ir_payload_geometries` 与 `xde_fallback_geometries`） | 专项回归报告包含来源统计 | 30bc823 |
| TASK-05 | `DFM-rs` 新增 `src/geometry/sheet_metal_reconstruction.rs`：平行对面测厚、同轴圆柱配对、内外圆柱过渡验证折弯、尖角独立验证、验证折弯干涉去重；`BrepQuery` 新增轻量 `edge_adjacent_faces`；`hole_face_boundary_distances_with_method` 过滤包围盒近似与非孔特征凹圆柱面 | DFM-rs 162 项测试全通过 | 30bc823 |
| TASK-06 | Cabinet 3 / W00011870 专项回归与 `DFM_DEBUG=1` 全量日志 | 见「测试结果」 | 30bc823 |
| TASK-07~08 | `AAG-rs` 审计；Process-GNN `applicable_processes` 收窄为 `cnc_machining` | AAG-rs 测试全通过 | 30bc823 |
| TASK-09 | 新增 `AAG-rs/src/manufacturing/router.rs`：工艺→任务→几何能力→参数→适用范围→权重/验证状态→模型选择，不回退到不适用模型 | 3 项路由单元测试通过 | 30bc823 |
| TASK-10 | `src/ai.rs` 改为通过 `router::route()` 选择模型并 `runtime.run(model_id, ...)`，移除固定 `"process-gnn"` 调用 | `cargo check --offline` 通过 | 30bc823 |
| TASK-11 | `ModelStatus` 细化 9 种状态；`registry.resolve()` 区分数据集缺失与权重/推理器缺失 | `router::untrained_models_report_explicit_status` 通过 | 30bc823 |
| TASK-12 | 缓存键补全 GeometryVersion/Definition/Occurrence/Topology/Feature/Model/Weights/Schema/Conditions/InputFingerprint；UI 删除固定禁用按钮与固定七项未评估，改由 ModelRegistry 动态生成；切换 DFM 工艺时失效 AI 状态缓存 | `cargo check --offline` 通过 | 30bc823 |

### 模型实际状态

| 模型 | 权重 | Predictor | 实际推理 | 准确率验证 |
|---|---|---|---|---|
| Process-GNN | 有（195,476 B，SHA-1 `914d8685...`） | 有（Candle） | 有 | 0.4367 / macro-F1 0.2826（自建合成 48 零件/1312 面测试集） |
| BenDFM | 无公开预训练权重 | 无 | 无 | 无（数据集下载受带宽阻塞，见 AI-BLOCKERS.md） |
| BenDFM-U | 无公开预训练权重 | 无 | 无 | 无（同上） |
| VIRL CNC Time | 无 | 无 | 无 | 无（TaskHeadNotTrained） |
| VIRL Additive Time | 无 | 无 | 无 | 无（TaskHeadNotTrained） |
| VIRL Residual Stress | 无 | 无 | 无 | 无（TaskHeadNotTrained） |
| VIRL Recoat Collision | 无 | 无 | 无 | 无（TaskHeadNotTrained） |

### 测试结果

- `run_cargo.cmd test --manifest-path D:/navifuse/DFM-rs/Cargo.toml --offline`：162 passed / 0 failed。
- `run_cargo.cmd test -p aag-rs --offline`：25 passed / 0 failed / 2 ignored。
- `run_cargo.cmd test --bin drafton exact_geometry:: --offline`：通过。
- `run_cargo.cmd build --release -p drafton --offline`：Finished（release）。
- 专项回归（同 Release 二进制，`DFM_DEBUG=1`）：
  - `drafton --dfm-report "D:/CAD图纸/Cabinet 3 step.STEP" diag/cabinet3-report.json sheet_metal`：41 几何 / 62 实例 / 1413 面，精确实体 41/41（CAD-IR 正式 33 + XDE 回退 8），26 个 18 面钣金件全部精确恢复；总耗时 11.5 s；`bend_interference` 12591 → 17。
  - `drafton --dfm-report "D:/navifuse/rvm/W00011870.step" diag/w00011870-report.json sheet_metal`：8 几何 / 50 实例 / 1611 面，精确实体 8/8（CAD-IR 正式 1 + XDE 回退 7），总耗时 18.4 s；`bend_interference` 87111 → 0，`errors` 14 → 4。

### 剩余阻塞

见 `AI-BLOCKERS.md`（BenDFM/Zenodo 下载带宽、VIRL 权重与任务头、Process-GNN 训练数据规模）。

### 下一轮任务

TASK-13 ~ TASK-18（钣金结构反向识别接入与反例回归）、TASK-19 / TASK-22 / TASK-23（BenDFM 原版 UV-Net 结构复现、小规模训练链路与 Rust/Candle Predictor 一致性验证）。

## 第二轮（TASK-13 ~ TASK-18、TASK-39 ~ TASK-47）

### 本轮完成

| 任务编号 | 实际修改 | 测试结果 | Commit |
|---|---|---|---|
| TASK-13~15 | 审计 Palmetto/AAG 复用能力；证据型测厚与内外圆柱/尖角折弯验证（第一轮已完成主体） | DFM-rs 全量测试通过 | da7b7d8 |
| TASK-16 | 新增 `DFM-rs/src/geometry/sheet_metal_regions.rs`：区域图（平板/折弯/翻边/孔/释放槽、连接、展开边界）与 `extra_metrics` 输出 | `tests/sheet_metal_regions.rs` 4 项通过；DFM-rs 166/0 | a0b6abe |
| TASK-17 | `classify_manufacturing_candidate` 显式声明确定性几何推断；`SheetMetal/Hybrid/Machining/Undetermined` 与空心壳/尖角反例 | 同上 | a0b6abe |
| TASK-39 | `src/ai.rs::evidence_comparison` 删除“DFM 无错误 ⇒ AI 预测正确”，改为同命题证据对照 | `ai::tests` 4 项通过；`test --bin drafton` 169 passed / 7 既有失败 | 28b8986 |
| TASK-40 | 钻孔/车削/铣削工步 vs DFM 孔/回转/型腔槽特征；非 CNC `not_applicable`；跳过识别 `not_verifiable` | 同上 | 28b8986 |
| TASK-41 | 四种模式完整实现；并行模式双后台线程 + 取消令牌 + `poll_ai_background`；复用核对条件/输入几何/权重版本 | `ai::tests` 7 项通过 | 98b6d09 |
| TASK-42 | `AAG-rs::AiPrediction` 新增 `task_id/input_source/dfm_rule_id/evidence/verification_status` 与 `unified_record()` 18 字段；`PredictionValue::Unavailable` 取代 NaN 占位 | `aag-rs` 测试全通过；Cabinet 3 CLI 1413 条预测记录 18 字段齐全、无 NaN/0 占位 | 4b37108 |
| TASK-43 | `VerificationStatus` 8 态；失败/未评估 `PredictionValue`/`Probability` 为 null；AI/DFM 结果互不覆盖 | `prediction.rs` 新增 2 项单元测试通过 | 4b37108 |
| TASK-44/45 | Ribbon 增加自动工艺候选、模型管理、任务进度、取消任务；属性栏未评估原因改为 ModelRegistry 动态生成 | `cargo check --bin drafton --offline` 通过 | 98b6d09 |
| TASK-47 | GUI/CLI 报告输出 `predictions`（统一 18 字段）、`verification_statuses`、`validation_metrics`、`input_signature`、`weights_version` | Cabinet 3 CLI CNC/钣金路由实测 | 98b6d09 |

### 测试结果

- `run_cargo.cmd test --manifest-path D:/navifuse/DFM-rs/Cargo.toml --offline`：166 passed / 0 failed。
- `run_cargo.cmd test -p aag-rs --offline`：全部通过（含 `process_gnn_parity` 3 项、`prediction` 6 项）。
- `run_cargo.cmd test --bin drafton --offline`：169 passed / 7 failed（7 项均为既有 `step_upstream` / `topology::brep_aag` / `machining::legacy_quiddity` 参照测试失败，与 AI/DFM 改动无关）；`ai::tests` 7/7 通过。
- `drafton --ai-report "D:/CAD图纸/Cabinet 3 step.STEP" diag/ai-unified-cnc.json cnc_machining`：41 几何 / 1413 面 / 1413 条统一预测记录，18 字段齐全，`InputSource=cad_ir_brep_payload`，6260 ms。
- `drafton --ai-report "D:/CAD图纸/Cabinet 3 step.STEP" diag/ai-unified-sheet.json sheet_metal`：`route=unsupported_process`，0 预测、0 几何，不回退至 Process-GNN。

### 剩余阻塞

见 `AI-BLOCKERS.md`（BenDFM 3.14 GB 数据集 25 KB/s 下载带宽、VIRL 无任务头权重、Process-GNN 精度未达目标、STEP 开放壳正式恢复缺口）。TASK-18/44/46 的真实折弯风险高亮与特征级 AI 高亮依赖 BenDFM 实际推理能力。

### 下一轮任务

TASK-48 ~ TASK-50（训练目录、可复现训练记录、SHA-256/SHA-1 权重管理）与 TASK-51 ~ TASK-55（真实模型回归、异常边界测试、workspace 格式/编译检查、Windows Release CI）。

## 第三轮（TASK-48 ~ TASK-50、TASK-53 ~ TASK-55）

### 本轮完成

| 任务编号 | 实际修改 | 测试结果 | Commit |
|---|---|---|---|
| TASK-48 | 新增 `AAG-rs/assets/manufacturing/model-manifest.json`；整理 `train/process_gnn`、`train/bendfm`、`train/virl` 目录 | 清单解析与逐模型检查测试通过 | f329f92 |
| TASK-49 | 新增 `AAG-rs/train/process_gnn/TRAINING-RECORD.json`（数据集版本、划分、种子、网络、参数、归一化、标签映射、指标、许可证、日志）；BenDFM/VIRL 目录记录真实阻塞与恢复条件 | 指标与 `metrics.json` 一致 | f329f92 |
| TASK-50 | `WeightSpec.sha256`、`file_sha256` 兼容既有 SHA-1；`ModelManifest::check_installed` 与 `--ai-model-check` 离线安装检查 | `manifest_verifies_sha1_and_sha256_and_reports_real_gaps` 通过；CLI 实测 installed_valid=1、blocked=7 | f329f92 |
| TASK-53 | 新增 `AAG-rs/tests/manufacturing/boundary.rs` 6 项异常边界测试；修复失败预测 granularity 校验与取消优先级 | `aag-rs` 全部测试通过（含 6 项边界测试） | 63b0c81 |
| TASK-54 | `cargo check --workspace --offline` 通过；`cargo test --workspace --offline` 172 passed / 7 既有失败 | 见 `AI-BLOCKERS.md` B-05 | 63b0c81 |
| TASK-55 | `.github/workflows/windows-build.yml` 增加离线模型资产检查与产物上传；修复 `resolve_model_root()` 清单定位 | 本机 Release 编译与 CLI 实测；远端 CI 未触发（B-06） | 63b0c81 |

### 测试结果

- `run_cargo.cmd test -p aag-rs --offline`：28 passed / 0 failed（含 6 项边界测试、清单 SHA-256 校验）。
- `run_cargo.cmd check --workspace --offline`：Finished。
- `run_cargo.cmd test --workspace --offline`：172 passed / 7 failed（7 项既有参照测试，见 B-05）。
- `run_cargo.cmd fmt --all -- --check`：7380 处既有格式差异，未全局重排（B-05）。
- `drafton --ai-model-check`：installed_valid=1（process-gnn，SHA-1+SHA-256 通过）、blocked=7（3 项 BenDFM + 4 项 VIRL，均声明真实缺口）。

### 剩余阻塞

见 `AI-BLOCKERS.md`（B-01~B-06）。

### 下一轮任务

TASK-19 / TASK-22 / TASK-23（BenDFM 全量数据集获取后训练与 Rust Predictor）、TASK-26 ~ TASK-31（Process-GNN 真实工业数据扩充与精度优化）、TASK-54（既有 7 项参照测试与格式债务专项修复）、TASK-55（远端 CI 触发与结果读取）。

## 第四轮（TASK-28 ~ TASK-31、TASK-44/46、TASK-54 根因）

### 本轮完成

| 任务编号 | 实际修改 | 测试结果 | Commit |
|---|---|---|---|
| TASK-28 | 新增 `AAG-rs/train/process_gnn/ablation.py`：8 组语义输入消融（面曲面/法向、位置/面积、边凹凸/曲线、图拓扑） | 11 组同一划分同种子实验全部完成；`ablation-report.json` | 42a00ca |
| TASK-29 | 对比 edge-conditioned GraphSAGE、GAT、AAGNet-like 门控残差、UV-Net-like 局部 patch 四种编码器 | 无编码器在 Accuracy 与 Macro-F1 上同时显著超过基线，保留生产结构 | 42a00ca |
| TASK-30 | 温度缩放、置信度拒绝曲线、标准化 L2 OOD 分数实验 | 拒绝与 OOD 区分度不足，生产 `AiPrediction.confidence` 保持 None | 42a00ca |
| TASK-31 | 输出 11 组完整指标（Precision/Recall、Macro/Weighted-F1、逐类准确率、混淆矩阵、ECE、Brier、推理耗时、参数量） | 75%/65% 目标未达，误分类根因指向合成数据标签，见 B-03 | 42a00ca |
| TASK-44/46 | `ai_pick` 反向同步结构树与三维视口；结果窗口新增独立“历史记录”视图；修正过时状态文案 | `ai::tests` 7/7 通过；`cargo check --bin drafton` 通过 | 2d8f54f |
| TASK-54 | 逐条诊断 7 项基线参照测试失败根因并写入 B-05；确认 CI 仅做 rustfmt 语法解析 | 未删除或放宽任何测试 | 2d8f54f |

### 测试结果

- `run_cargo.cmd test --bin drafton --offline ai::tests`：7 passed / 0 failed。
- `run_cargo.cmd check --bin drafton --offline`、`run_cargo.cmd build --release --bin drafton --offline`：通过。
- `python train/process_gnn/ablation.py --data ... --out train/process_gnn/ablation-report.json`：11 组变体全部完成，报告含完整指标与不确定性实验。
- `python train/process_gnn.py --data ... --out diag/ablation-check` 独立复核：0.4070 / macro-F1 0.3108（与已发布权重 0.4367 / 0.2826 存在训练随机性差异，已在验证文档说明复现口径）。

### 剩余阻塞

见 `AI-BLOCKERS.md`（B-01~B-06）；B-03 为 Process-GNN 精度目标未达的根因，B-05 为 7 项基线参照测试失败。

### 下一轮任务

TASK-54（在独立专项中对齐上游 `cadrum`/`quiddity` 或重写参照夹具以修复 7 项基线失败）、TASK-55（远端 CI 触发与结果读取）、TASK-19/22/23（BenDFM 数据集镜像与 Rust UV-Net Predictor）、TASK-27（真实工业加工工步标签数据）。

## 第五轮（截图实测诊断：制造类型候选显示、属性面板精确几何、板厚测量证据）

### 症状与根因

用户以 `Cabinet 3 step.STEP`（41 几何 / 1413 面 / 62 实体）与 `W00011870.step` 反馈两张截图：

1. DFM 面板显示 41 个几何 / 2182 项问题，AI 面板却显示“尚无 DFM 制造类型候选判断”。
   - 根因：DFM-rs 已对所有几何输出确定性候选（Cabinet 3：37/41 `SheetMetal`，实测板厚 3/1.5/5/1.0 mm，8 处验证折弯），候选位于 `ProcessAnalysis.notes`；`ai_apply_process_candidate()` 却只读 `DfmGeometryResult.notes`（适配器注释），导致恒定假阴性。
2. 右侧属性面板显示“拓扑类型 Mesh / 体积 0.000 / 表面积 0.000”，与状态栏“41 个精确几何 / 1413 面”矛盾。
   - 根因：`draw_properties` 硬编码 `if self.ir_document.is_some() { "Mesh" } else { "Solid" }`，且 CAD-IR 导入的 `ModelItem.volume/area` 固定为 0.0；没有从 `ir_exact_bundle` 读取精确 B-Rep。
3. Cabinet 3 2182 项中 406 项 `very_thin_sheet` 错误与 921 项 `minimum_hole_edge_distance` 警告来自 0.0707 mm 伪板厚。
   - 根因：`surface_pairs()` 只检查法向相反与投影重叠，未检查第二面位于第一面内侧；XDE 回退几何上相距 0.0707 mm 的背向空缝被当成板厚，薄壁聚类过滤又恰好只保留该伪簇。另有同轴圆柱对未检查凸/凹径向法向，导致 W00011870 出现 0.178 mm 伪板厚。

### 本轮修改

| 模块 | 修改 | 测试 |
|---|---|---|
| `src/dfm.rs` | 新增 `dfm_manufacturing_candidate_summary()` 汇总 `ProcessAnalysis.notes / metrics` 的确定性候选；DFM 状态行附候选结论与实测板厚/验证折弯；新增 `candidate_summary_reads_process_analysis_notes` 单测 | `dfm::tests` 5/5 通过 |
| `src/ai.rs` | `ai_apply_process_candidate()` 改读候选汇总；属性面板自动显示候选结论；无可用模型时改为明确的 NotEvaluated 提示而非“载入 CAD-IR/点击开始评估”误导；后台 DFM 状态同步候选 | `ai::tests` 7/7 通过 |
| `src/main.rs` | 属性面板从 `ir_exact_bundle` 读取真实拓扑类型、精确体积/表面积（按 `unit_scale_to_mm` 换算）与几何来源；无精确几何时才回退“仅显示网格” | Release 编译通过 |
| `DFM-rs/src/geometry/sheet_metal_reconstruction.rs` | 平行面对增加“第二面位于第一面内侧”见证；同轴圆柱对增加“一凸一凹径向法向”见证；新增 `outward_slit_is_not_measured_as_sheet_thickness` 回归测试 | `dfm-rs` 167/0 通过 |

### 实测结果

- `cargo test --offline`（DFM-rs）：167 passed / 0 failed（含新增回归测试）。
- `cargo test --bin drafton --offline -- dfm::tests ai::tests`：12 passed / 0 failed。
- `drafton --dfm-report "Cabinet 3 step.STEP" ... sheet_metal palmetto_compatible`：41 几何 / 1413 面，错误 742→382，警告 1440→1488；确定性候选 37/41 `SheetMetal`、4/41 `Undetermined`；37 个几何实测板厚为 3.0/1.5/5.0/1.0 mm（含 7 个原伪 0.0707 mm 几何恢复为 1.5 mm）。
- `drafton --dfm-report "Cabinet 3 step.STEP" ... sheet_metal industrial_corrected`：错误 134、警告 1417（工业修正模式消除 Palmetto 原版以板厚代理孔边距的 885 条误报）。
- `drafton --dfm-report "W00011870.step" ... sheet_metal palmetto_compatible`：8 几何 / 1611 面，错误 220→63、警告 233→137；消除 0.178 mm 伪板厚；确定性候选 6/8 `Machining`、2/8 `Undetermined`（7/8 几何仍来自 XDE 受控回退，几何证据不足以支持等厚钣金判定）。
- AI 预测仍按模型适用边界：仅 `cnc_machining` 注册 `process-gnn`，`sheet_metal` 明确报告 `NotEvaluated`、不回退到不适用模型、不以 DFM 规则结果冒充 AI 预测。

### 剩余阻塞

见 `AI-BLOCKERS.md`（B-01~B-06）：钣金/增材/注塑/熔模 AI 权重缺失，Process-GNN 精度未达目标，STEP 开放壳正式恢复缺口，7 项既有参照测试与格式债务，远端 CI 未触发。

## 第六轮（用户实测反馈：默认规则误报、自动工艺候选、按钮灰显、重复入口、Tab 顺序）

### 修改清单

| 问题 | 修复 | 文件 |
|---|---|---|
| 默认 `PalmettoCompatible` 规则导致 Cabinet 3 满屏红（382 错误 / 1876 项） | 默认规则模式改为 `IndustrialCorrected`（GUI/CLI/恢复内置），保留 Palmetto 原版为可选对照 | `src/dfm.rs` |
| 同一薄壁几何逐面重复报 `very_thin_sheet`（36 条错误） | 合并同厚度的 `very_thin_sheet` 违规为 1 条几何级记录，保留全部 face refs 供三维着色 | `DFM-rs/src/process/sheet_metal.rs` |
| 同一物理折弯的内/外圆柱面各算一次折弯（单几何最多 60 处） | `detect_verified_bends` 按折弯线+角度去重，保留内半径（制造折弯半径） | `DFM-rs/src/geometry/sheet_metal_reconstruction.rs` |
| 候选摘要显示极端值“实测板厚 0.200 mm / 单几何折弯最多 60 处” | 改为中位数板厚 + 范围、验证折弯合计 + 中位数 | `src/dfm.rs` |
| 手动“自动工艺候选”按钮多余且触发两次 | 删除按钮，在 DFM 分析完成时自动应用确定性候选，仅工艺变化时写一条日志 | `src/ai.rs`、`src/dfm.rs` |
| 开始评估及多数按钮灰显 | 开始评估、结果管理、可行性/性能按钮全部可点击；缺模型时给出明确 NotEvaluated 原因而非灰显；仅“取消任务”在无任务时禁用 | `src/ai.rs` |
| “评估设置”与“模型管理”完全重复 | 删除 Ribbon 与面板中的重复“评估设置”按钮，只保留“模型管理” | `src/ai.rs`、`src/main.rs` |
| 工程图 Tab 顺序错误 | 改为 `文件、视图、拓扑识别、加工识别、DFM 分析、AI 评估预测、工程图、帮助` | `src/main.rs` |

### 实测结果

- `DFM-rs` 全量测试 167 passed / 0 failed；Drafton `dfm::tests + ai::tests` 12/12。
- `drafton --dfm-report "Cabinet 3 step.STEP" out.json sheet_metal industrial_corrected`：41 几何 / 1413 面，错误 **382→91**、警告 **1494→894**、总问题 **1876→985**，11.9s；确定性候选仍 37/41 `SheetMetal`；实测板厚中位 3.0 mm（0.2～5.0 mm）、验证折弯合计 210 处（中位 4 处/几何，单几何最多 37 处，原 60 处）。
- 剩余 91 条错误均为真实几何超限：90 条 `minimum_bend_radius_general`（内圆角 R<1.5 mm）+ 1 条 `very_thin_sheet`（几何 41 局部 0.2 mm 薄壁）。
- AI 模型边界不变：仅 `cnc_machining` 注册 `process-gnn`，`sheet_metal` 报告 `NotEvaluated`，不以 DFM 规则结果冒充 AI 预测。

## 第七轮（Ribbon 冗余 UI 清理）

- 删除 `AI 评估预测` Ribbon「综合评估」组中的`任务状态`标签与`取消任务`按钮（分析模式与任务状态已在「模型管理 / AI 评估设置」中管理）；取消后台任务入口改为仅在模型管理窗口后台任务运行时显示。
- 删除多余的`历史记录`视图：Ribbon 按钮、结果窗口标签页与 `AiViewMode::History` 渲染分支全部移除；运行日志是唯一的任务历史入口，快照数据仍保留在导出报告中。
- `dfm::tests + ai::tests` 12/12 通过。
