# Quiddity / Haecceity 依赖审计

审计日期：2026-12-20

## 当前直接依赖

| 依赖 | 位置 | 当前用途 | 迁移目标 |
|---|---|---|---|
| `quiddity = 0.7.3` | `Drafton/Cargo.toml` | 原版加工特征、尺寸规划、Evidence | `drafton-recognition` 原生识别、FeatureDocument、GeometryQuery |
| Haecceity API（经 `quiddity` 暴露） | `src/upstream_hlr.rs`, `src/machining/legacy_quiddity.rs`, `src/drawing_requirements.rs` | B-Rep 转换、HLR、剖切、PMI 和识别证据 | CAD-IR/OCCT 查询层、原生 HLR/识别层 |
| `occt-hlr` | workspace crate、`src/drawing_engine.rs` | HLR 对照和备用投影 | 最新原生识别迁移方案中的 OCCT 隐线投影承担模块 |

## 主要调用面

- `src/upstream_hlr.rs` 直接构造 Haecceity Part、View、Plane，并调用 HLR 和 section。
- `src/machining/legacy_quiddity.rs` 直接使用 Quiddity recognition/evidence、feature family、dimensioning 和成员关系。
- `src/drawing_requirements.rs` 直接调用 Quiddity dimensioning 生成尺寸规划。
- `src/native_pmi.rs`、`src/native_feature_notes.rs` 消费原版尺寸与加工特征证据。
- `src/drawing_sheet.rs` 将原版 PMI 结果绘制为工程图 SVG。

## 间接依赖

- `occt-topology` 提供 OCCT 精确恢复、邻接和身份审计。
- `cad-ir-consumer` 提供 CAD-IR B-Rep、AAG 输入、实体变换和显示网格。
- `src/topology/brep_aag.rs`、`src/topology/topology_features.rs` 已有原生 AAG 和拓扑几何基础。

## 迁移解释

Quiddity/Haecceity 当前调用点是待移植功能的来源和基准，不是目标架构中的长期运行时后端。迁移方式是逐项把几何查询、AAG 属性、识别规则、证据状态和尺寸规划功能移入 Drafton 现有 Rust/CAD-IR/AAG 模块，再替换调用点并删除依赖。不能把适配器改名后视为迁移完成，也不能一次性复制旧库源码形成第二套内核。

2026-12-21 范围修正：当前只推进 STEP 的原版能力和结果映射；CAD-IR 新识别入口暂缓。原版孔识别、孔阵列和面归属直接复用，新增 STEP 特征清单采用完整 `recognition/6` 记录和现有拓扑映射，不计入算法依赖已移除的完成率。
