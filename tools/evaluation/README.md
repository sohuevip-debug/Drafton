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

以上数字仅为示例，必须与实际导出、真实标签和独立核对后的面映射一致。所有面（含背景）必须一一对应。禁止假设 CAD-IR source_index 等于数据集 STEP 面索引。尚无 MFInstSeg 原始标注自动转换、几何面映射或批量 STEP 识别入口。class_map 由实际标签语义确定，不预设孔壁等于任意数据集孔类；未映射预测计入独立类别及 FP。

raw 统计全部实例，primary 只统计无冲突、非局部、独立几何候选；排除数量单独记录。匹配使用同类面集合 IoU 阈值和最大基数一对一匹配（确定性 IoU 优先遍历，非全局最大 IoU 权重）。报告实例 TP/FP/FN、Precision/Recall/F1、逐类面集合 IoU、匹配及误漏识别的面 ID，跨模型总体指标按实例微平均。空分母为 null。默认拒绝未完成搜索的库存；显式 override 只用于诊断，不作为验收。未包含底面指标和官方 MFInstSeg 全套指标。
