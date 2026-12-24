# 原生识别 API 迁移台账

| Source API/能力 | Drafton 调用位置 | 原职责 | 原生替代 | 状态 |
|---|---|---|---|---|
| Haecceity `Part`/B-Rep conversion | `src/machining/legacy_quiddity.rs` | 将 CAD-IR 拓扑转换为原版 B-Rep | `GeometryQuery` + CAD-IR BRepTopology | 未迁移 |
| Haecceity HLR View | `src/upstream_hlr.rs` | 可见/隐藏线投影 | 现有 `drawing_engine`/OCCT 对照层或独立 HLR | 未迁移 |
| Haecceity section | `src/upstream_hlr.rs` | 剖切轮廓 | OCCT section + CAD-IR source mapping | 未迁移 |
| Quiddity feature evidence | `src/machining/legacy_quiddity.rs` | 加工特征候选、成员、拒绝原因 | `FeatureRecord` + `RecognitionEvidence` | 未迁移 |
| Quiddity feature family catalog | `src/machining/legacy_quiddity.rs` | 33 类菜单和类别映射 | 原生 `FeatureFamily` catalog | 部分已有 |
| Quiddity dimensioning | `src/drawing_requirements.rs` | 尺寸和中心线规划 | 原生 GeometryQuery + Feature/PMI binding | 未迁移 |
| Quiddity face/edge member links | `src/machining/legacy_quiddity.rs` | 特征面归属和组合关系 | AAG ownership/parent-child relation | 部分已有 |
| Haecceity curve/surface evaluation | CAD-IR/OCCT bridge | 解析曲线和曲面求值 | CAD-IR GeometryQuery | 部分已有 |
| Quiddity serialization | inventory/export paths | 原版结果序列化 | Drafton FeatureDocument | 未迁移 |

迁移规则：查询失败必须返回错误或 `Unknown` 证据，不能转换为零值、空集合或默认平面。
