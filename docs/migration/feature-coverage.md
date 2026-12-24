# 原生识别功能覆盖基线

## 已有原生基础

- `topology/brep_aag.rs` 已提供面节点、共享边、流形关系和部分二面角分类。
- `topology/topology_features.rs` 已提供拓扑几何类别和关系输出。
- `machining/legacy_quiddity.rs` 已有严格输入校验、来源 ID 映射、拒绝记录和部分过渡特征处理。
- `drawing_requirements.rs` 已能消费原版尺寸规划，但尚未提供原生尺寸规划器。

## 原生识别缺口

- 没有独立的 `GeometryQuery` trait 和统一容差策略。
- 没有持久化 AAG 文档和缓存版本键。
- 没有强类型 `FeatureDocument`、`FeatureRecord`、`FeatureFamily`、`EvidenceStatus` 和 `RecognitionEvidence` 作为原生输出契约。
- 孔、槽、型腔、台阶、凸台、圆角、倒角、回转体和阵列尚未由原生调度器统一运行。
- 没有统一 FeatureResolver 处理复合孔、阵列、相交孔、圆角共享面等合法冲突。
- 面归属覆盖率和识别准确率尚未分开形成原生报告。

## 当前规则

原版识别结果仍作为基准对照使用。未经独立真实数据集验证，不把 Quiddity 输出当作原生实现完成，也不把网格结果用于加工特征识别。
