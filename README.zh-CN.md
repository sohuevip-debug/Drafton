# Drafton

[English](README.md) | **简体中文**

**面向工业设计与智能制造的 CAD 工程分析平台**

CAD Engineering, Technical Drawing & AI-assisted Manufacturing Analysis

[![Version](https://img.shields.io/badge/version-0.3.0-blue)](Cargo.toml)
[![Rust](https://img.shields.io/badge/Rust-2024-orange)](Cargo.toml)
[![Platform](https://img.shields.io/badge/platform-Windows%20x64-blue)](.github/workflows/windows-build.yml)
[![License](https://img.shields.io/badge/license-PolyForm%20Noncommercial-lightgrey)](LICENSE)
[![Windows Build](https://github.com/sohuevip-debug/Drafton/actions/workflows/windows-build.yml/badge.svg)](https://github.com/sohuevip-debug/Drafton/actions/workflows/windows-build.yml)

## 项目简介

Drafton 是以 Rust 为主体开发的桌面 CAD 工程软件，面向机械设计、工艺工程、制造评估及工业三维数据分析。项目致力于打通从异构 CAD 数据、精确几何与拓扑、工程特征识别，到二维工程图、可制造性分析（DFM）和 AI 制造预测的完整数据链路。

Drafton 不以替代完整参数化 CAD 建模系统为当前目标，而是让已有工业模型能够被读取、理解、分析并用于下游工程决策。核心原则是 **B-Rep First、统一数据模型、可追溯的工程结果、确定性分析与 AI 协同**。

## 核心能力

| 模块 | 功能范围 |
| --- | --- |
| CAD 数据接入 | 通过 CAD-IR 统一异构 CAD 数据、几何定义、装配实例、单位与变换 |
| 精确几何 | 基于 cadrum / OCCT 恢复 B-Rep，维护面、边、顶点及原始拓扑 ID |
| 三维可视化 | GPU 渲染、装配浏览、模型选择、几何高亮与分析结果着色 |
| 拓扑几何分析 | 面边类型、属性邻接图、几何关系及拓扑证据 |
| 加工特征识别 | 对接 Quiddity 与 AAG-rs，面向孔、槽、型腔、轴、圆角、倒角等特征 |
| 工程图 | HLR 隐藏线投影、多视图、图纸工作区、标注候选、PMI 与图纸导出 |
| DFM 分析 | 工艺规则、几何检查、壁厚、拔模、刀具可达性、倒扣及报告 |
| AI 评估预测 | 模型注册、按需推理、面级工艺分类、零件级汇总、AI/DFM 结果对照 |

上述为当前代码覆盖的功能方向，并不表示所有格式、特征类别、工艺规则或预测模型均已完成生产级验证。

### 1. 多格式 CAD 与精确几何

CAD-IR 是统一的数据入口，目标覆盖 STEP、SolidWorks、Inventor、NX、CATIA、Creo 等工业 CAD 格式。通过 Definition / Occurrence 分离管理零件定义与装配实例，并保留几何和拓扑身份。

精确 B-Rep 用于几何查询、特征识别、工程图与制造分析；显示网格用于 GPU 渲染。两者通过拓扑映射关联，不将三角网格等同于精确实体。无法恢复的几何应保留诊断，并明确标识近似分析或不可评估状态。

不同原生格式的精确恢复率、复杂曲面和装配兼容性仍需逐模型回归验证。

### 2. 几何理解与加工特征识别

Drafton 将几何拓扑分析与加工语义识别分离：

- 几何拓扑层：曲面、曲线、面邻接、凸凹、相切、同轴及共面等关系。
- 加工语义层：识别由多个拓扑实体组成的制造特征，关联组成面、尺寸及位置。
- AAG-rs：提供属性邻接图及图学习相关能力。
- Quiddity：复用上游识别与标注规划能力，避免重复实现成熟算法。

识别结果通过稳定的 Face / Edge ID 关联三维视口，为工程图和 DFM 提供可复用的几何证据。

### 3. 二维工程图与 PMI

工程图模块围绕精确几何投影、隐藏线消除、图纸组织和工程标注展开。当前源码包含 Haecceity 投影路径与 OCCT HLR 回退路径，以及图纸工作区、图纸文档、人工编辑、审核、导出和 PMI 相关模块。

目标是建立三维模型、加工特征、二维投影与工程标注之间的关联，逐步完善多视图自动布局、多 Sheet 管理和自动出图。

### 4. DFM 可制造性分析

通过独立 DFM-rs 引擎，将精确几何、加工特征与工艺规则结合，面向 CNC 加工、钣金、注塑及增材制造等工艺开展分析。

- 几何检查与工艺约束评估。
- 材料、设备、刀具及规则阈值配置。
- 规则启停、JSON / CSV 规则包管理。
- 问题分级、关联面高亮、分析着色与 JSON 报告。
- 相同几何定义的重复装配实例共享分析结果。

分析质量取决于输入几何完整性、规则配置及工艺数据。近似结果不应作为精确制造结论。

### 5. AI 制造评估与预测

AI 模块采用独立模型注册表与按需推理机制，复用 AAG-rs 的制造推理运行时。当前已包含 Process-GNN 面级工艺分类接入、概率结果、零件级汇总、面级着色、结果缓存及报告导出。

工艺类别包括粗车、粗铣、钻孔、精车、精铣及钻铰、车磨、铣磨、钻磨等组合工艺。

研发方向还包括制造可行性评估（BenDFM / BenDFM-U）及制造性能预测（VIRL），例如 CNC 加工时间、增材制造时间与制造残余应力。相关任务依赖可用数据、模型权重、任务头及独立验证，不能视为已经可用的预测能力。

**AI 预测不替代确定性 DFM。** 两者可以独立执行并进行结果对照；缺少权重、输入不满足要求或模型被隔离时，系统应报告不可评估原因，不生成虚构预测值。

## 系统架构

```mermaid
flowchart TD
    A["工业 CAD 文件"] --> B["CAD-IR · 统一数据模型"]
    B --> C["cad-ir-consumer · 精确几何恢复"]
    C --> D["cadrum / OCCT · B-Rep"]
    B --> E["装配与显示数据"]
    D --> E
    D --> F["拓扑提取 / AAG"]
    F --> G["Quiddity / 加工特征"]
    D --> H["Haecceity / OCCT HLR"]
    H --> I["工程图 / PMI"]
    G --> I
    D --> J["DFM-rs · 确定性分析"]
    G --> J
    F --> K["AAG-rs · AI 推理"]
    J --> L["制造评估与结果对照"]
    K --> L
    E --> M["egui / wgpu · 桌面视口"]
    I --> M
    L --> M
```

## 技术栈与项目组成

| 组件 | 职责 |
| --- | --- |
| Rust 2024 | 应用主体、数据处理、工程业务逻辑 |
| egui / eframe 0.38 | 原生桌面界面 |
| wgpu 30 | GPU 渲染 |
| [CAD-IR](https://github.com/sohuevip-debug/cad-IR) | CAD 格式适配与统一中间表示 |
| [cadrum](https://github.com/sohuevip-debug/cadrum) / OCCT | 精确几何内核及 Rust 封装 |
| cad-ir-consumer | CAD-IR 到精确几何及显示场景的转换 |
| occt-topology | OCCT 拓扑与属性提取 |
| occt-hlr | OCCT 隐藏线投影适配及回退 |
| [AAG-rs](https://github.com/sohuevip-debug/AAG-rs) | 属性邻接图、特征分析与 AI 制造推理 |
| Quiddity / Haecceity | 特征识别、投影与工程标注能力 |
| [DFM-rs](https://github.com/sohuevip-debug/DFM-rs) | 独立可制造性分析引擎 |

## 获取与构建

当前主要开发和验证平台为 Windows x64（MSVC）。可在 [Releases](https://github.com/sohuevip-debug/Drafton/releases) 或 [Windows Build Actions](https://github.com/sohuevip-debug/Drafton/actions/workflows/windows-build.yml) 查看是否存在可下载的构建产物。

### 源码构建

需要 Rust 1.95.0、MSVC C++ 构建工具及 Windows SDK，并具备相关依赖仓库的读取权限。OCCT 原生依赖由 cadrum 构建流程处理。

当前 Cargo 配置要求 CAD-IR 与 DFM-rs 位于 Drafton 的同级目录：

```text
workspace/
├── Drafton/
├── cad-IR/
└── DFM-rs/
```

在依赖已经检出且版本兼容的前提下，于 Drafton 目录执行：

```powershell
rustup toolchain install 1.95.0
rustup target add x86_64-pc-windows-msvc --toolchain 1.95.0
cargo +1.95.0 metadata --format-version 1
cargo +1.95.0 build --release --target x86_64-pc-windows-msvc -p cadrum
cargo +1.95.0 build --release --target x86_64-pc-windows-msvc -p drafton
```

预期可执行文件路径：`target/x86_64-pc-windows-msvc/release/drafton.exe`。

CAD-IR 当前属于受限访问依赖，CI 需要配置具有读取权限的 `PRIVATE_DEPS_TOKEN` 或 `SAICAD`。具体依赖版本以 [Cargo.toml](Cargo.toml) 和 [Windows 构建配置](.github/workflows/windows-build.yml) 为准。当前并非无需授权即可独立构建的发行包；构建命令也不代表当前提交已经通过完整 CI。

## 开发路线

| 方向 | 后续重点 |
| --- | --- |
| CAD 数据 | 原生格式精确 B-Rep 恢复、复杂曲面、装配变换与大模型性能 |
| 可视化 | 法线、轮廓线、光照、材质、抗锯齿及大装配 GPU 资源管理 |
| 特征识别 | 真实数据集逐类准确率、实例分割及拓扑映射验证 |
| 工程图 | 投影精度、自动标注、多 Sheet 布局及工程图交付质量 |
| DFM | 工艺规则覆盖率、精确几何证据与真实制造案例验证 |
| AI | 权重与数据集管理、预测精度、适用域、模型版本及不确定性 |
| 工程化 | Windows Release、可复现构建、性能基准与端到端回归 |

## 贡献与反馈

欢迎通过 [Issues](https://github.com/sohuevip-debug/Drafton/issues) 提交问题、功能建议与可复现案例。几何、识别和制造分析问题建议附上软件版本、模型格式、预期结果、实际结果及诊断日志；仅上传有权共享的模型。

## 许可证

本项目采用 [PolyForm Noncommercial License 1.0.0](LICENSE)，允许许可证规定的非商业用途，不属于允许自由商业使用的 OSI 开源许可证。商业使用须另行获得相应授权。第三方组件遵循各自许可证。

Drafton 目前处于持续开发阶段，分析与预测结果应由专业人员复核，不应未经验证直接用于生产决策。

---

**Drafton — From CAD Geometry to Manufacturing Intelligence.**
