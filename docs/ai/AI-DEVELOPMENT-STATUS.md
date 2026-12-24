# Drafton AI 制造评估预测系统 — 开发状态

基线：`sohuevip-debug/Drafton@main` 2715a85；本轮提交 30bc823（代码）、81bf934（状态文档）；DFM-rs 本地提交 da7b7d8（无远端）（2026-12-24），本地 `D:/navifuse/Drafton` 已建立可恢复 Git 基线，DFM-rs 独立仓库 `D:/navifuse/DFM-rs`。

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

TASK-13 ~ TASK-18（钣金结构反向识别接入与反例回归）与 TASK-19 / TASK-22 / TASK-23（BenDFM 原版 UV-Net 结构复现、小规模训练链路与 Rust/Candle Predictor 一致性验证）。
