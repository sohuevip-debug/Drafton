# Drafton 原生特征识别引擎迁移方案
Quiddity / Haecceity 功能完整迁移、原生重建及依赖移除

本方案可以直接交给其他具备本地代码读写、编译、测试及 Git 提交能力的 AI 执行，作为正式开发任务书。

迁移的目的不是简单地替换两个依赖库，也不是再增加一层适配器，而是将 Drafton 当前依赖 Quiddity / Haecceity 实现的有效功能，完整迁移到基于 CAD-IR、Rust 和 B-Rep 属性邻接图的原生识别引擎中。

最终实现：
- 拓扑几何特征识别完全自主化。
- 加工特征识别完全自主化。
- 统一持久化 B-Rep 属性邻接图（AAG）。
- STEP、Inventor、SolidWorks、NX 等格式共享识别引擎。
- 特征识别结果与三维模型、工程图、尺寸标注建立稳定关联。
- 通过真实数据集验证识别准确率。
- 最终彻底移除 Quiddity / Haecceity 的直接及间接依赖。
必须坚持 Rust 优先、B-Rep 优先，不引入新的大型第三方识别库，不使用 Mesh 近似识别替代精确几何识别。

一、首先明确两个库的职责和迁移边界
根据上游项目公开的架构，Quiddity 和 Haecceity 并不是两个独立的特征识别器。Haecceity 提供底层几何能力，Quiddity 在其基础上进行制造特征识别，而 Draftwright 使用两者实现工程图生成。
GitHub+2

原有技术架构

迁移后的目标架构

1.1 Haecceity 功能迁移分配
原有功能	迁移目标
STEP 文件解析	现有 OCCT STEP / XDE
B-Rep 数据结构	CAD-IR
拓扑关系查询	原生 AAG
曲线求值及导数	CAD-IR / OCCT 几何查询层
曲面求值及导数	CAD-IR / OCCT 几何查询层
UV 参数与修剪域	CAD-IR
点、边、面距离	原生几何查询层
点在实体内外判定	OCCT / 原生查询层
面积、体积、质心	OCCT / 原生测量层
几何相交与截面	OCCT
HLR 隐线投影	occt-hlr
几何公差管理	CAD-IR 及统一容差策略
PMI 语义解析	CAD-IR PMI / STEP XDE
PMI 表达及绘制	Drafton 工程图模块

不要重新开发一个 Haecceity 几何内核。

Drafton 已经采用 CAD-IR 和 OCCT，应当复用现有精确几何能力，仅补齐识别器所需的查询接口，避免形成第三套 B-Rep 数据结构。
1.2 Quiddity 功能迁移分配
原有功能	迁移目标
几何分类	原生拓扑几何分析
加工特征识别	原生加工特征识别器
面归属分析	AAG + Feature Ownership
特征参数测量	Geometry Query
特征组合与阵列	Feature Composition
零件自然坐标系	Local Frame Analysis
几何指纹	Feature Fingerprint
不同版本特征匹配	Feature Correspondence
特征证据与拒绝原因	Recognition Evidence
识别结果序列化	Drafton 原生 Feature Document
PMI 特征关联	Feature / PMI Binding


二、开发边界与强制约束
项目	强制要求
主开发语言	Rust
C++	仅允许必要的 OCCT 适配
C 语言	不使用
C ABI	不新增
动态库	不新增
OCCT	沿用项目 OCCT 8.0.2 静态链接路线
CAD-IR	唯一统一几何交换模型
Mesh	本阶段不参与加工特征识别
AI 神经网络识别	本阶段不引入
CADMPEG	仅作为参考，不引入依赖
Analysis Situs	作为 AAG 架构参考
Quiddity / Haecceity	逐项移植功能，旧调用仅临时用于基准核对，完成后删除
WASM	Rust 识别核心不绑定 Windows 或 OCCT C++ 类型

禁止为了迁移而将所有 CAD 格式重新导出为 STEP，再调用 STEP 专用识别器。

禁止把旧库源码整体复制进 Drafton，修改 crate 名称后声称迁移完成。

禁止修改原始测试模型以规避识别错误。

禁止通过放宽拓扑校验、扩大容差、硬编码模型名称等方式制造测试通过。

三、第一阶段：现有代码审计与迁移基线
这是正式开发的第一步，不能跳过。

Drafton 已经有原生识别代码，包括直槽、矩形型腔、几何拓扑分析和面匹配等实现，必须先检查并复用，不能推倒重来。
3.1 审计现有依赖
执行：
cargo metadata --format-version 1

cargo tree --workspace -i quiddity

cargo tree --workspace -i haecceity

rg -n -i "quiddity|haecceity" .


逐项核查 Cargo.toml、Cargo.lock、Rust 源码、工程图模块、识别模块、测试代码、CI 配置和序列化接口。

生成：
docs/migration/
    dependency-audit.md
    api-mapping.md
    feature-coverage.md
    baseline-results.json
    migration-status.md


3.2 建立 API 迁移台账
每个实际调用的旧库 API 必须记录：
字段	内容
Source API	原始函数或类型
Caller	Drafton 调用位置
Responsibility	实际功能
Native Replacement	原生替代模块
Input Contract	输入语义
Output Contract	输出语义
Test Coverage	对应测试
Status	未迁移 / 已实现 / 已验证

3.3 建立旧引擎基准
冻结当前依赖版本与 Git Commit，使用同一批模型分别记录旧引擎和原生引擎结果。

基准内容包括特征类型、数量、面集合、尺寸、坐标、方向、耗时、未识别面、拒绝原因和内存占用。

旧引擎结果只能作为对照，不能直接作为正确答案。真实标签和人工确认的几何证据优先。

四、第二阶段：统一原生识别架构
以下目录是建议的模块划分。执行 AI 必须先检查现有项目结构，尽量在已有 crate 内完善，不要重复创建功能相同的模块。
建议模块结构

Drafton/
├── cad-ir-consumer/
├── occt-hlr/
├── drafton-recognition/
│   └── src/
│       ├── geometry/
│       │   ├── query.rs
│       │   ├── tolerance.rs
│       │   ├── measurement.rs
│       │   ├── classification.rs
│       │   └── local_frame.rs
│       ├── topology/
│       │   ├── graph.rs
│       │   ├── adjacency.rs
│       │   ├── convexity.rs
│       │   ├── continuity.rs
│       │   └── virtual_aag.rs
│       ├── recognition/
│       │   ├── holes.rs
│       │   ├── slots.rs
│       │   ├── pockets.rs
│       │   ├── planar_recess.rs
│       │   ├── bosses.rs
│       │   ├── steps.rs
│       │   ├── fillets.rs
│       │   ├── chamfers.rs
│       │   ├── grooves.rs
│       │   ├── turned.rs
│       │   ├── patterns.rs
│       │   └── freeform.rs
│       ├── evidence/
│       ├── fingerprint/
│       ├── correspondence/
│       ├── validation/
│       ├── document.rs
│       └── engine.rs
├── drafton-drawing/
└── tests/
    ├── synthetic/
    ├── regression/
    └── datasets/



4.1 统一几何查询接口
识别器不得直接读取 STEP 实体，也不得直接访问 OCCT C++ 类型。

建议定义 Rust Trait，以下是接口设计示意，并非可直接编译的现有项目代码。
pub trait GeometryQuery {
    fn face_geometry(
        &self,
        face: FaceId,
    ) -> Result<SurfaceGeometry, QueryError>;

    fn edge_geometry(
        &self,
        edge: EdgeId,
    ) -> Result<CurveGeometry, QueryError>;

    fn face_normal(
        &self,
        face: FaceId,
        uv: Point2,
    ) -> Result<Vector3, QueryError>;

    fn face_area(
        &self,
        face: FaceId,
    ) -> Result<f64, QueryError>;

    fn edge_length(
        &self,
        edge: EdgeId,
    ) -> Result<f64, QueryError>;

    fn classify_point(
        &self,
        solid: SolidId,
        point: Point3,
    ) -> Result<PointClassification, QueryError>;

    fn face_boundary(
        &self,
        face: FaceId,
    ) -> Result<FaceBoundary, QueryError>;
}


接口还必须逐步补齐：
几何能力	要求
曲线求值	3D Curve、2D P-Curve
曲面求值	点、一阶及二阶导数
参数反求	3D Point → UV
修剪域判定	内环、外环、周期跨界
曲率	主曲率、高斯曲率、平均曲率
距离	点面、点边、边边、面面
投影	最近点及有效参数
实体判定	Inside、Outside、On、Unknown
测量	长度、面积、体积、质心
几何关系	共面、同轴、平行、垂直、相切

不得将查询失败转换为零值、空集合或者默认平面。

五、第三阶段：完整迁移 Haecceity 的几何基础能力
5.1 几何类型支持
类型	必须支持
解析曲线	Line、Circle、Ellipse
二次曲线	Parabola、Hyperbola
自由曲线	Bezier、BSpline、NURBS
解析曲面	Plane、Cylinder、Cone、Sphere、Torus
构造曲面	Extrusion、Revolution、Offset
自由曲面	BezierSurface、BSplineSurface、NURBS
相交曲线	Intersection Curve
修剪曲线	Trimmed Curve
特殊边	Seam Edge、Degenerate Edge

5.2 B-Rep 拓扑完整性
必须保持以下层级的原始关系：

重点解决当前 CAD-IR 精确恢复中尚未完全解决的复杂问题：
问题	实施要求
Loop Role	明确 Outer、Inner、Unknown，不盲猜
CoEdge 方向	区分 Edge、CoEdge、Face 方向
Seam	同一条 Edge 保留两侧参数曲线
周期曲面	正确处理 U/V 周期展开
NURBS	保留节点、权重、阶数、控制点
P-Curve	保留每个 CoEdge 对应的参数曲线
退化边	保留拓扑意义，不误删
开放 Shell	支持局部分析，不冒充闭合实体
内部空腔	保留独立内 Shell
多实体	按 Solid 分别识别
非流形拓扑	明确诊断，不伪造普通邻接

5.3 统一容差系统
建立 TolerancePolicy，统一管理线性、角度、参数、曲率和测量容差。

必须考虑源文件精度、零件尺寸、单位转换及 OCCT 原生容差。

例如：
\[
\varepsilon_L=\max(\varepsilon_{\text{source}},
\varepsilon_{\text{abs}},L\varepsilon_{\text{rel}})
\]

同时设置合理上限，防止大型零件上的容差过大而吞掉微小特征。

所有识别器共享该策略，禁止每个模块各自定义一套互相冲突的容差。

六、第四阶段：建设持久化 B-Rep 属性邻接图
这是整个迁移工程的核心，优先级高于继续增加单独的加工特征识别器。

以 Analysis Situs 的 AAG 架构为参考，在 Rust 中建设统一属性邻接图。
AAG 工作原理示意
面作为节点，共享拓扑边作为连接，并记录曲面类型、凸凹性、连续性等属性。
6.1 面节点属性
每个 Face Node 至少记录：
属性	内容
Identity	GeometryId、SolidId、TopologyId
Surface	曲面类型及几何参数
Orientation	实体外法向及方向
Area	修剪后的真实面积
Centroid	面质心
Bounds	局部包围盒
Loops	内环、外环
Axis	解析曲面轴线
Radius	圆柱、圆锥、圆环相关半径
Curvature	曲率属性
Quality	精确、近似、缺失、无效
Provenance	来源及拓扑映射

6.2 邻接边属性
每条共享边应保留：
属性	内容
Shared Edge	原始 EdgeId
Adjacent Faces	相邻面
CoEdges	两侧或多侧 CoEdge
Curve Type	曲线类型
Convexity	Convex、Concave、Smooth、Mixed、Unknown
Dihedral Angle	二面角及变化范围
Continuity	G0、G1、G2、Unknown
Seam	是否周期接缝
Degenerate	是否退化边
Manifold	是否流形邻接
Evidence	判定证据

同一对 Face 可能共享多条 Edge，不能将其粗暴合并为一条邻接关系。
6.3 凸凹性判定
必须使用共享边切向、两侧正确朝向的曲面法向及实体方向联合计算。

对于曲线边、自由曲面和复杂修剪边，应在多个有效参数位置采样验证。

禁止仅根据两个面的法向点积判定凸凹。
6.4 虚拟折叠 AAG
这是复杂加工特征识别的关键能力。

对于带圆角、倒角、过渡面的孔、槽、型腔，应建立虚拟邻接关系，恢复主加工面之间的逻辑连接。

要求保留原始 AAG 不变；虚拟图作为派生视图；每条虚拟边记录原始过渡面及证据。

不能为了识别型腔直接删除真实圆角面。
6.5 持久化及装配复用
AAG 按 Definition / Geometry 构建，而不是按 Occurrence 重复构建。

同一个零件在装配体中出现 100 次，应只执行一次几何分析及加工特征识别，实例通过变换矩阵获得显示位置。

缓存键应包含几何版本、拓扑版本、容差策略版本和识别器版本。几何变化后必须使缓存失效。

七、第五阶段：拓扑几何特征完整迁移
这一部分独立于加工特征识别，并且为加工识别提供基础属性。
编号	功能	主要输出
G01	平面识别	法向、面积、边界
G02	圆柱面识别	轴线、半径、长度
G03	圆锥面识别	轴线、锥角
G04	球面识别	球心、半径
G05	圆环面识别	主半径、次半径
G06	NURBS 曲面识别	阶数、周期性、曲率
G07	直线边识别	长度、方向
G08	圆弧及圆识别	圆心、半径、角度
G09	椭圆识别	长短轴、方向
G10	自由曲线识别	参数及连续性
G11	内外环识别	环方向及角色
G12	共面关系	面组
G13	同轴关系	轴线组
G14	平行关系	面组、边组
G15	垂直关系	几何关系
G16	相切关系	相切链
G17	凸凹连接	边属性
G18	对称关系	对称轴、对称面
G19	几何连续性	G0/G1/G2
G20	厚度分析	局部及整体厚度
G21	局部坐标系	零件自然方向
G22	内部空腔	空腔面集合
G23	自由曲面区域	连续面组
G24	实体完整性	拓扑及几何诊断

验收要求：每种几何识别结果均可映射回原始 TopologyId，支持三维高亮，不依赖 STEP 文件中的实体编号。

八、第六阶段：加工特征完整迁移
Quiddity 上游包含孔、槽、型腔、凸台、台阶、沟槽、圆角、倒角、回转体、阵列等大量特征族，并不只是基础的孔和槽识别。
GitHub+1


因此，不能只完成几个基础识别器就删除旧库。
8.1 孔类识别
优先级：P0。
特征	必须验证的条件
通孔	贯通实体、两个有效开口
盲孔	单侧开口、有效孔底
阶梯孔	同轴分段及半径变化
沉孔	大小圆柱段及环形台阶
沉头孔	圆锥段与孔轴一致
锪平孔	有效环形平面
锥孔	锥角及有效开口
交叉孔	相交孔腔与真实边界
斜孔	非主轴方向的孔
双 D 形孔	圆弧及平面修剪组合
螺纹孔	显式螺纹几何或 PMI 证据
孔阵列	基础孔实例与空间规律

识别过程：
圆柱面 / 圆锥面候选
        ↓
判断内壁或外壁
        ↓
同轴面合并
        ↓
修剪域及圆周覆盖验证
        ↓
开口与底面分析
        ↓
多段孔结构组合
        ↓
孔类型分类
        ↓
尺寸测量及证据验证


禁止将所有圆柱面识别为孔，禁止将光滑圆柱孔凭直径推断为螺纹孔。
8.2 槽类识别
优先级：P0。
编号	类型
S01	两端开放直槽
S02	单端开放直槽
S03	封闭矩形盲槽
S04	矩形贯通槽
S05	圆端盲槽
S06	圆端贯通槽
S07	半圆底槽
S08	圆弧槽
S09	轴上键槽
S10	内孔键槽
S11	V 形槽
S12	燕尾槽
S13	T 形槽
S14	带圆角或倒角的槽
S15	矩形贯通缺口

已有的 planar_recess.rs 应继续复用和增强。

槽类识别必须综合侧壁、底面、端壁、开口、截面轮廓及虚拟折叠 AAG。

尺寸输出应包含长度、宽度、深度、方向、端部半径和开口类型。
8.3 型腔类识别
优先级：P0。
编号	类型
P01	矩形封闭型腔
P02	圆端型腔
P03	圆形型腔
P04	多边形型腔
P05	开放矩形型腔
P06	开放圆形型腔
P07	带岛型腔
P08	多层型腔
P09	带圆角型腔
P10	带倒角型腔
P11	自由曲面型腔
P12	截面凹区

型腔识别不能只依赖平行壁面。必须恢复入口边界、侧壁集合、底面、开口类型、内部岛及深度变化。
8.4 圆角、倒角与过渡面
优先级：P0。
功能	要求
等半径圆角	半径及相切验证
变半径圆角	沿过渡链测量半径变化
内圆角	凹过渡
外圆角	凸过渡
连续圆角链	跨面追踪
角点圆角	多条圆角交汇
自由曲面过渡	NURBS 连续性验证
等距倒角	两侧倒角距离
非等距倒角	独立距离
距离角度倒角	距离及角度
连续倒角链	多边连接

识别必须判断过渡面与主面之间的实际关系。

不能把所有圆环面识别为圆角，也不能把所有狭窄斜平面识别为倒角。
8.5 台阶与凸台
优先级：P1。
特征族	子类型
台阶	贯通台阶、斜台阶、圆形台阶
斜坡	单斜坡、双斜坡
层级	多级平面、立壁
凸台	圆柱凸台、多边形凸台
凸垫	平面凸垫、异形凸垫
加强筋	直筋、斜筋、三角筋
筋阵列	重复加强筋

利用材料内外关系区分凸台和型腔，不能仅依赖曲面类型。
8.6 轴类与回转特征
优先级：P1。
功能	输出
回转体识别	主轴、回转轮廓
阶梯轴	轴段及直径
圆柱轴段	直径、长度
圆锥轴段	锥角、端部直径
轴肩	位置、台阶高度
环形沟槽	槽宽、槽深
端面沟槽	内外径、深度
O 形圈槽	截面及位置
退刀槽	轮廓、尺寸
径向重复轮廓	周期及重复数
圆周端面特征	圆周分布规律

8.7 阵列识别
优先级：P1。

阵列必须建立在已经识别并验证的基础特征上。
类型	验证参数
线性阵列	方向、间距、数量
矩形阵列	两个方向及间距
圆形阵列	中心、轴线、角间距
镜像阵列	镜像平面
多层阵列	分层位置及规律
不完整阵列	缺失位置及有效实例

阵列只是对基础特征的组合，不应导致孔、槽等原始特征重复计数。
8.8 扩展加工特征
优先级：P2。
功能	实施要求
螺旋弹簧	螺旋路径、丝径、圈数
显式螺纹	螺距、轴线、旋向
薄壁实体	壁厚及对应面
板件	板厚、平面区域
钣金体	折弯区域及板厚关系
多边形毛坯	外轮廓及厚度
内部通道	截面及连通关系
内部空腔	封闭空腔边界
自由曲面区域	面组及连续性

以上是建议迁移覆盖范围，其中新增扩展项与当前 Drafton 实际调用的旧库功能应分别登记，不能混淆迁移完成率。

九、第七阶段：识别引擎调度与特征冲突消解
所有识别器必须进入统一调度引擎，不能在 Ribbon 按钮事件中分别运行不同的几何分析代码。

9.1 特征冲突消解
建立统一 FeatureResolver。

需要处理：
冲突	处理方式
通孔与阶梯孔	基础孔段归入复合孔
槽与型腔	按开口、边界及截面语义区分
圆角与圆柱孔	按过渡关系区分
凸台与轴段	按实体结构及回转关系区分
阵列与基础特征	建立父子关系
多个候选共享面	按证据、角色和特征关系处理
相交孔共享边界	允许合法交叠
同一特征重复候选	规范化后去重

不能简单规定每个 Face 只能属于一个 Feature，因为圆角、复合孔、阵列和相交加工特征可能存在合法的共享关系。
9.2 特征识别证据
每个识别结果必须具备明确的证据状态。
状态	含义
Verified	所需几何条件已验证
Partial	部分条件已验证
Ambiguous	存在多个合理解释
Unsupported	当前算法不支持
Rejected	不满足识别条件

不允许仅输出一个置信度数字而没有几何依据。
9.3 面归属统计
借鉴 Quiddity 的 Face Accounting 思路，为每个有效 B-Rep 面记录归属。

例如：加工特征面、基础实体面、过渡面、共享面、自由曲面、未解释面、无效面。

面归属统计覆盖率达到 100%，不等于加工特征识别准确率达到 100%。 两项指标必须分别计算。

十、第八阶段：原生 Feature Document 数据结构
建议使用统一的强类型 Rust 数据模型，替代旧库输出结构。
pub struct FeatureRecord {
    pub id: FeatureId,
    pub geometry_id: GeometryId,
    pub solid_id: SolidId,

    pub family: FeatureFamily,
    pub kind: FeatureKind,

    pub faces: Vec<FaceId>,
    pub edges: Vec<EdgeId>,

    pub parameters: FeatureParameters,
    pub local_frame: LocalFrame,

    pub parent: Option<FeatureId>,
    pub children: Vec<FeatureId>,

    pub status: EvidenceStatus,
    pub evidence: Vec<RecognitionEvidence>,
}


pub struct FeatureDocument {
    pub schema_version: u32,
    pub geometry_revision: GeometryRevision,

    pub features: Vec<FeatureRecord>,
    pub face_accounting: FaceAccounting,

    pub diagnostics: Vec<Diagnostic>,
    pub statistics: RecognitionStatistics,
}


10.1 特征 ID 稳定性
FeatureId 不得依赖识别遍历顺序、随机数或临时数组索引。

应当结合 GeometryId、SolidId、特征类型、规范化面集合及稳定拓扑身份生成。

同一模型重复识别应获得稳定结果；对于拓扑重新编号或模型修改后的跨版本匹配，应使用几何指纹和特征对应算法，而不是假设 TopologyId 永远不变。
10.2 特征指纹
实现 FeatureFingerprint，包含特征类型、几何尺寸、局部位置、轴线、面类型分布、邻接结构、边界签名及相邻特征关系。

指纹用于重复特征识别、阵列识别、跨版本匹配和缓存校验。
10.3 模型版本对应
迁移旧库实际使用的特征对应能力，实现新增、删除、尺寸变化、位置变化、拓扑变化及无法可靠匹配等状态。

十一、第九阶段：多 CAD 格式统一识别
这一阶段必须解决当前 STEP 与原生 CAD 格式识别入口不统一的问题。
格式	解析入口	识别入口
STEP	OCCT / XDE	Native AAG
Inventor	CAD-IR	Native AAG
SolidWorks	CAD-IR / Parasolid 数据	Native AAG
NX	CAD-IR / Parasolid 数据	Native AAG
CATIA	CAD-IR	Native AAG
Creo	CAD-IR	Native AAG
JT Mesh	网格数据	本阶段不支持
STL / OBJ / GLB	网格数据	本阶段不支持

11.1 STEP 直接打开与导入统一
用户直接打开 STEP 和通过 CAD-IR 导入 STEP，必须最终使用同一个识别核心和相同的 Feature Document。

不能出现直接打开识别正常，而导入后识别出零个 B-Rep 构件的情况。
11.2 装配体识别
按照 Definition + Occurrence 模型工作。

必须验证多层子装配、重复零件、柔性装配、矩形阵列、圆形阵列、单位转换、镜像实例、隐藏构件及抑制构件。

对于只有 Mesh 而没有有效 B-Rep 的构件，应明确显示不支持精确识别的原因，而不是返回空结果后宣称成功。

十二、第十阶段：工程图与 PMI 功能迁移
识别依赖移除与工程图依赖移除是两个独立的验收关口。

即使原生加工特征识别全部完成，如果 Draftwright 或工程图模块仍然通过 Haecceity 调用几何投影、截面或 PMI 功能，也不能宣称依赖已彻底移除。
12.1 工程图几何能力
功能	替代路线
正投影	OCCT HLR
隐藏线	HLRBRep_HLRToShape
可见线	VCompound
隐藏边	HCompound
轮廓线	OutLineVCompound
光顺边	Rg1LineVCompound
剖面	OCCT Section
投影曲线去重	Rust
端点合并	Rust
闭环轮廓	EdgeWalker 类算法
投影曲线归属	CAD-IR TopologyId

投影曲线需要保留源 EdgeId、FaceId 或明确的派生轮廓来源。轮廓线不一定对应真实 B-Rep Edge，不能强行建立错误的一对一关系。
12.2 特征与工程图关联
特征	工程图标注
通孔	直径、贯通符号
盲孔	直径、深度
沉孔	两级直径及深度
沉头孔	直径、角度
槽	长度、宽度、深度
型腔	边界尺寸及深度
圆角	R 半径
倒角	距离、角度
轴类	直径及轴向长度
阵列	数量、间距、分布角

12.3 PMI 功能
必须审计当前是否实际使用以下功能：
PMI 能力	迁移要求
AP242 尺寸读取	保留原始语义
几何公差	GD&T 数据结构
基准	Datum、Datum System
注释	文本及关联
螺纹标注	原始语义与几何区分
PMI 与 Face 关联	稳定拓扑映射
PMI 图形表达	原生绘制
PMI 写回	如现有产品使用则必须迁移

不能把从几何推测的尺寸、公差或螺纹属性冒充文件中原本存在的 PMI。

十三、第十一阶段：Drafton 前端及交互迁移
保留此前确定的 Ribbon 布局，将识别功能分为两大组。
Drafton UI 布局示意文件

显示

特征识别

工程图


拓扑几何


加工特征


全部识别


清除高亮





构件属性

加工特征
孔类

2

通孔 001
Ø10 × 20
通孔 002

槽类

1

圆角

0



示意数据，仅用于说明布局与高亮联动，不代表实际识别结果。
前端必须支持两类识别独立执行、全部识别、按特征族分类、特征数量统计、尺寸属性展示、三维双向选择、装配实例高亮、识别进度和失败原因显示。

识别核心不应依赖 UI，必须可以独立通过命令行和集成测试运行。

十四、第十二阶段：真实数据集与准确率验证
这是是否允许删除 Quiddity / Haecceity 的主要依据。
14.1 测试数据来源
数据集	主要用途
MFInstSeg	加工特征分类及实例分割
AAGNet 数据集	属性邻接图及面标签验证
NIST MBE PMI	PMI 及几何测量
FreeCAD 示例模型	复杂零件
Too Tall Toby	实际机械零件
CAD-Convert corpus	装配及位置变换
Drafton 现有测试集	历史缺陷回归
Inventor 原生模型	CAD-IR 识别
SolidWorks 原生模型	Parasolid / CAD-IR 识别
NX 原生模型	装配及精确几何
Rust / OCCT 生成模型	可控精确几何测试

参考项目：
- Quiddity / Haecceity
- Draftwright
- Analysis Situs
- AAGNet / MFInstSeg
14.2 独立参考面签名
必须完成之前尚未闭环的 MFInstSeg 独立参考签名采集工作。

参考签名必须独立于 Drafton 被测识别器生成，包含面类型、面积、质心、曲率、边界签名、邻接关系及标签。

禁止直接假设数据集中的 Face Index 与 OCCT 或 CAD-IR 中的 Face Index 一致。

无法可靠映射的样本必须计入映射失败统计，不得直接排除。
14.3 三级回归流程
第一级：快速回归

100



每批识别器修改后运行
第二级：分层回归

1,000



阶段提交前运行
第三级：正式验收

全量



移除依赖前运行完整测试集

100 和 1000 模型测试应采用固定种子及分层抽样，确保覆盖低频和困难特征，而不是简单取文件列表前 100 个。
14.4 必须输出的指标
\[
Precision=\frac{TP}{TP+FP}
\]

\[
Recall=\frac{TP}{TP+FN}
\]

\[
F1=\frac{2PR}{P+R}
\]

\[
FaceIoU=\frac{|F_{\mathrm{pred}}\cap F_{\mathrm{true}}|}
{|F_{\mathrm{pred}}\cup F_{\mathrm{true}}|}
\]

特征实例匹配应同时考虑类型、面集合 IoU 和必要的几何参数，采用一对一匹配，避免重复候选提高召回率。

另外必须输出解析成功率、B-Rep 恢复率、面映射成功率、特征覆盖率、尺寸误差、拒绝率、运行时间 P50/P95/P99、内存峰值及崩溃数量。
14.5 Quiddity 公开基准
Quiddity 0.5.1 公开报告中，对 MFInstSeg 测试集 9,375 个模型给出了以下召回率。这些数字可作为外部参考，不代表 Drafton 当前已经达到的水平。
GitHub+1

Quiddity 公开特征召回率
孔



96%


圆角



87%


型腔



85%


O 形圈槽



85%


通道



74%


台阶



71%


槽



63%


倒角



54%



全部特征召回率

77%

上游自报基准，正式迁移验收仍需冻结 Drafton 当前依赖版本并在相同数据上重新测量。
14.6 建议原生引擎目标
特征	目标 Precision	目标 Recall
基础孔类	≥98%	≥97%
复合孔类	≥95%	≥95%
圆角	≥95%	≥92%
倒角	≥95%	≥85%
直槽	≥96%	≥93%
复杂槽	≥92%	≥85%
型腔	≥95%	≥92%
台阶	≥93%	≥90%
凸台	≥95%	≥92%
阵列	≥97%	≥95%

这些是建议研发目标，并非已经测得的结果。正式移除依赖的最低条件是：在冻结的同一基准集、相同匹配规则下，原生引擎达到经过确认的功能等价标准，不出现未经批准的逐类准确率退化。

十五、第十三阶段：彻底移除 Quiddity / Haecceity
迁移期间可以将旧引擎保留为测试基准，但生产代码必须逐项切换至已移植的原生实现。
15.1 切换顺序
步骤	工作
1	原生几何查询接口完成
2	原生 AAG 完成
3	拓扑几何识别切换
4	基础加工特征切换
5	复杂及复合特征切换
6	Feature Document 切换
7	UI、高亮及工程图切换
8	PMI 及其他间接依赖迁移
9	真实数据集全量验证
10	移除旧引擎生产依赖
11	清理适配层及 Cargo.lock
12	Windows Release 完整构建

15.2 最终依赖检查
cargo tree --workspace -i quiddity

cargo tree --workspace -i haecceity

cargo tree --workspace --all-features

rg -n -i "quiddity|haecceity" \
  --glob "*.rs" \
  --glob "Cargo.toml" \
  --glob "Cargo.lock"


最终生产依赖树和发布构建不得包含这两个库。

如果 Draftwright 仍然间接依赖它们，应当将 Drafton 所需的工程图功能迁移到原生 Drawing Engine，或者在许可证允许的前提下重构相应调用边界。

引用或迁移上游源码时必须保留必要的许可证及版权声明。尤其需要注意 Draftwright 与 Quiddity 的许可证并不相同。

十六、推荐开发批次及提交顺序
建议将整个工程分为以下 24 个开发批次，其他 AI 应当按顺序连续执行，而不是每完成一项就停下来等待确认。
迁移开发任务清单

0/24



[ ] 01. 依赖及源码全面审计


P0
[ ] 02. 冻结旧引擎基准及功能台账


P0
[ ] 03. 统一 Geometry Query 接口


P0
[ ] 04. 修复 B-Rep / Loop / CoEdge / P-Curve


P0
[ ] 05. 持久化 AAG 及稳定 ID


P0
[ ] 06. 凸凹性、相切及连续性分析


P0
[ ] 07. 拓扑几何特征完整迁移


P0
[ ] 08. 虚拟折叠 AAG


P0
[ ] 09. 孔类及复合孔识别


P0
[ ] 10. 直槽及复杂槽识别


P0
[ ] 11. 型腔及复杂边界识别


P0
[ ] 12. 圆角倒角及过渡链


P0
[ ] 13. 台阶、凸台、加强筋


P1
[ ] 14. 轴类、回转体及沟槽


P1
[ ] 15. 阵列及复合特征


P1
[ ] 16. 扩展特征及实际依赖补齐


P1
[ ] 17. Feature Document、指纹及证据


P1
[ ] 18. 多格式与装配统一入口


P1
[ ] 19. UI、属性面板及高亮联动


P1
[ ] 20. 工程图、HLR、PMI 迁移


P1
[ ] 21. MFInstSeg 签名及 100 模型回归


P0
[ ] 22. 1000 模型及原生格式回归


P0
[ ] 23. 全量数据集验证与依赖移除


P0
[ ] 24. Windows x64 Release 发布验收


P0
 复制开发任务清单
此清单用于后续开发跟踪，初始全部未勾选不代表已有代码全部未实现，而是尚未按本迁移方案完成正式验收。

十七、编译、测试及最终交付要求
考虑到 Drafton Windows 完整编译耗时较长，不应该每修改一个识别器就触发一次完整 Release 构建。

采用分层验证策略。
验证层级	执行时机
Rust fmt	每批修改
Cargo check	每批修改
模块单元测试	每批修改
识别器集成测试	每批修改
100 模型回归	识别算法修改后
1000 模型回归	阶段结束
Workspace 编译	阶段结束
全量数据集	最终验收
Windows Release	关键里程碑及最终交付

最终必须满足：
验收项目	标准
CAD-IR	编译及测试通过
CAD-IR Consumer	编译及测试通过
原生识别引擎	全部必要测试通过
NX	编译及装配回归
Inventor	编译及装配位置回归
SolidWorks	编译及真实模型回归
CATIA / Creo	不引入新的解析退化
OCCT 8.0.2	静态链接成功
cadrum	链接成功
occt-hlr	编译及投影测试通过
Drafton Release	编译成功
Windows x64 EXE	生成并上传
Quiddity	生产依赖为零
Haecceity	生产依赖为零
数据集	输出真实准确率报告
历史缺陷	不得出现已修复问题回退

最终交付物应包括：
Drafton.exe

migration-final-report.md
dependency-audit.md
api-mapping.md
feature-coverage.md

benchmark-100.json
benchmark-1000.json
benchmark-full.json

precision-recall-f1.csv
face-iou.csv
geometry-measurement.csv
performance-report.csv

failed-models.json
unsupported-features.json
dependency-tree.txt
windows-build-log.txt



十八、直接交给其他 AI 的开发执行指令
下面这段可以和上面的完整方案一起交给 Codex、Claude Code 或其他具有本地开发能力的 AI。
Drafton 原生特征识别引擎迁移任务
你是本项目的实际开发执行者，不是方案咨询人员。
项目目标
在现有 Drafton、CAD-IR、cad-ir-consumer、OCCT、occt-hlr 架构基础上，完整迁移 Quiddity 和 Haecceity 的实际使用功能，建设原生 Rust B-Rep 特征识别引擎，并在真实数据集验证通过后彻底移除这两个依赖。
工作目录
- Drafton：D:\navifuse\Drafton
- CAD-IR：检查实际工作区位置。
- GitHub：sohuevip-debug/Drafton
先检查实际目录、Git 状态、当前分支、依赖版本及未提交修改，不要覆盖用户已有工作。
强制技术路线
1. Rust 为主，不使用 C 语言，不新增 C ABI，不新增动态库。
2. OCCT 使用项目现有静态链接路线，C++ 仅用于必要适配。
3. CAD-IR 是统一 B-Rep 数据交换模型，不再创建第三套几何内核。
4. 所有 CAD 格式共享同一个原生识别核心。
5. 以 Analysis Situs 为参考，完善持久化 B-Rep 属性邻接图。
6. 仅进行 B-Rep 精确特征识别，不引入 Mesh 近似识别。
7. 复用现有原生识别代码，特别是已有的 planar_recess、面匹配、拓扑分析及加工特征识别模块。
8. Quiddity / Haecceity 仅作为迁移期间的基准对照，不得成为原生识别器的运行时后备。
9. 不得将其他 CAD 格式重新导出 STEP 后调用旧识别器。
10. 保持 Definition / Occurrence、GeometryId、TopologyId 及 Face / Edge 双向映射正确。
开发顺序
严格按照完整迁移方案执行：
- 第一批：依赖审计、实际 API 台账、旧引擎基准。
- 第二批：统一几何查询、精确 B-Rep、P-Curve、Loop、CoEdge。
- 第三批：持久化 AAG、凸凹性、连续性、虚拟折叠 AAG。
- 第四批：拓扑几何特征及孔、槽、型腔。
- 第五批：圆角、倒角、凸台、台阶、回转体、沟槽。
- 第六批：阵列、复合特征、扩展特征。
- 第七批：特征证据、面归属、稳定 ID、指纹、版本对应。
- 第八批：STEP、Inventor、SolidWorks、NX 等格式统一入口及装配回归。
- 第九批：UI、属性面板、高亮、工程图、HLR、PMI。
- 第十批：MFInstSeg 独立参考签名及 100、1000、全量真实数据集验证。
- 第十一批：移除 Quiddity / Haecceity 直接及间接依赖。
- 第十二批：Windows x64 Release 编译、EXE 生成及最终验收。
执行要求
不要只输出计划，不要反复询问是否继续。

自行读取源码、修改代码、执行编译、运行测试、分析失败、修复问题，并按阶段进行 Git 提交。

每次应尽量完成一批相互关联的任务，避免只修改少量代码就停止。

不允许通过修改测试模型、删除失败样本、放宽校验、硬编码模型名称或虚构测试结果实现验收。

不得把代码编译通过等同于功能完成。

发现原生 CAD 解析器或 CAD-IR 几何数据存在问题时，应当修复真正的数据源问题，不得在识别器内掩盖。

每次提交前必须进行对应的局部编译和测试。阶段结束后执行完整工作区验证。
准确率要求
对真实数据集输出逐类 Precision、Recall、F1、Face IoU、尺寸误差、解析失败率、识别失败率、面映射失败率和性能统计。

冻结当前旧库版本，在相同数据集和匹配规则下进行原生引擎与旧引擎对照。

旧引擎不是绝对正确答案，应结合真实标签和几何证据判定。

未达到功能等价和准确率验收前，不得提前移除旧库。
最终验收
1. 拓扑几何与加工特征识别全部使用原生引擎。
2. 工程图和 PMI 不再间接调用 Quiddity / Haecceity。
3. 所有已迁移特征均有真实回归测试。
4. Cargo 生产依赖树不再包含 Quiddity / Haecceity。
5. CAD-IR、Consumer、OCCT、cadrum、occt-hlr 和 Drafton Release 编译通过。
6. Windows x64 EXE 生成并上传。
7. 提供完整迁移报告、测试结果、失败模型清单及 Git Commit。
8. 所有未完成或不支持的功能必须如实登记，不得虚报完成率。
现在开始实际执行第一批任务，并连续推进后续开发。





十九、当前最重要的开发优先级
结合 Drafton 已经完成的部分原生识别代码，以及此前 CAD-IR 精确拓扑恢复遇到的问题，我建议不要再无序地增加加工特征类型，而是集中解决以下五个核心工程：
01
精确 B-Rep 数据完整性

Loop Role、CoEdge、P-Curve、NURBS、周期曲面及拓扑身份。


02
统一持久化 AAG

消除各识别器重复构建邻接关系的问题。


03
虚拟折叠 AAG

解决圆角、倒角打断孔、槽、型腔逻辑边界的问题。


04
真实数据集准确率

完成独立参考面签名、面映射及三级回归。


05
工程图与间接依赖清理

确保识别迁移完成后不会继续通过 Draftwright 引入旧库。



最终目标不是在 Drafton 中重新造一个 Quiddity 或 Haecceity，而是利用 CAD-IR + OCCT + 原生 Rust AAG，构建一套支持多种原生 CAD 格式、装配复用、精确特征识别和自动工程图的统一引擎。

本方案结合了此前 Drafton 的开发进展及上游公开资料，但本轮没有实际读取 Drafton 最新仓库源码，因此具体 API 调用数量、现有模块覆盖率、当前依赖版本仍需执行 AI 在第一阶段核实。文中的目录结构、接口设计和准确率目标属于建议实施规范，并非已经完成的代码或实测结果。










      






给我个word完整版就行





 







下载 Word：Drafton — Quiddity / Haecceity 完整功能迁移方案.docx

文档包含19个章节、24项开发任务，涵盖原生架构、功能迁移、AAG、加工特征识别、工程图、真实数据集回归、依赖移除及最终编译验收标准，并附有直接交给其他 AI 的开发执行指令。

原方案中的交互图已转换为可编辑文字和表格。具体 API 和当前代码完成度仍需执行 AI 核实。

可以直接下载交给其他 AI 开发。
本计划以《Drafton 统一迁移实施方案及工程图 Ribbon 重新设计.docx》为唯一阶段依据。每一阶段必须完成代码、GitHub Windows Release、真实模型回归和结果报告后，才进入下一阶段。

## 阶段 01：STEP 精确 B-Rep 闭环

### 1.1 身份与装配

- 固化 OCCT/XDE Definition/Occurrence 到 CAD-IR Geometry/Node 的一一对应报告。
- 对 Face、Edge、Vertex 记录唯一 ID、来源实体、实例路径和世界变换。
- 对重复几何、重合实例、缺少所有者和歧义匹配统一 fail-closed，并输出原因。
- 统计毫米、英寸和未知单位下的局部/世界坐标转换。

### 1.2 几何覆盖

- 补齐圆、椭圆、圆柱、圆锥、球、环面和 NURBS 的参数域与参考轴核验。
- 完成内环、外环、Seam、退化边和周期曲面记录。
- 完成一般 P-Curve 的保留、验证和不支持原因输出。
- Inventor/非 STEP 三角化只能作为显示兜底，不能覆盖精确 B-Rep 失败原因。

### 1.3 验收

- 四个 STEP 参考模型逐 Face/Edge 对照。
- 单实体、多实体、内腔、重复实例和复杂装配各一组。
- 生成 `step-stage1-report.json`，包含成功率、歧义、拒绝原因和单位统计。

## 阶段 02：原版识别闭环

- 建立 33 类 Quiddity family 对照表。
- 每类输出数量、参数、组成 Face/Edge、几何位置和来源 ID。
- 区分 accepted、supporting、deferred、rejected 和 incomplete。
- 对真实样本输出逐模型逐类别差异报告。
- 只有原版明确提供的能力才映射到 UI，不根据几何邻近猜测类别。

## 阶段 03：HLR 与剖切闭环

- 补齐 Front、Back、Left、Right、Top、Bottom 六个正交方向。
- 接入等轴测和任意方向正投影。
- 完成可见线、隐藏线、光顺边、轮廓线和相贯线分类。
- 接入全剖、半剖、局部剖、阶梯剖和断面图。
- 对 Haecceity 与 OCCT 比较几何误差、隐藏关系、来源 ID 和剖切轮廓。

## 阶段 04：工程图数据模型

- 完善 DrawingDocument 的 SourceModel、DrawingAssociation 和版本迁移。
- 将 DrawingView、DrawingCurve、DrawingAnnotation 作为真正可编辑对象使用。
- 保存视图关系、投影方向、位置、比例、样式、模板和来源实体。
- 加入文档结构校验和旧版本升级路径。

## 阶段 05：Ribbon 与工作区

- 完成图纸、视图、剖切、标注、样式、布局、输出七个 Ribbon 组。
- 完成图纸树、二维视口、属性面板和 Sheet 管理的状态同步。
- 支持基础视图、关联投影视图、拖动布局、旋转、比例和投影对齐。
- 完成二维对象选择到三维 Face/Edge 的双向高亮。

## 阶段 06：自动标注与制图标准

- 接入 Quiddity 已验证的线性尺寸、直径、半径、孔、深度、阵列和中心线。
- 形成可编辑 DrawingAnnotation，不再只把标注作为 SVG 文本。
- 加入标注样式、单位、小数精度、箭头、字体、线宽和剖面线样式。
- 禁止根据几何形状擅自推断公差、粗糙度和工艺要求。

## 阶段 07：输出与 STEP 全流程验收

- 保持 SVG 和 Drafton JSON 输出。
- 增加 PDF、DXF、PNG 和打印输出。
- 完成三批 STEP 真实模型验收：基础零件、复杂曲面/多实体、复杂装配/批量图纸。
- 统计解析成功率、身份映射率、识别对照、HLR/剖切、标注一致性、耗时和内存。
- Windows Release 和真实模型通过后再评估 `occt-hlr` 清理。

## 阶段 08：其他 CAD 格式推广与清理

- 按 SolidWorks、Inventor、NX、Creo、CATIA 顺序接入统一 B-Rep/识别/HLR 接口。
- 各格式只负责解析和来源数据，不重复实现识别器和 HLR。
- 对装配位置、透明/隐藏状态、缺失外部引用和网格兜底建立独立报告。
- 最后才删除旧识别残留、固定四视图过渡逻辑和 `occt-hlr`。

## 当前执行顺序

1. 先完成阶段 01 的 STEP 身份、几何和单位审计输出。
2. 再完成阶段 02 的 33 类识别对照。
3. 再完成阶段 03 的六正交方向和剖切入口。
4. 之后补齐工程图 3.5、3.8、3.9、3.10。
5. 最后进入 PDF/DXF/PNG、真实模型验收和其他 CAD 推广。

本计划不把未验证的代码标记为已完成。每一阶段的验收结果单独记录，失败样本保留在统计分母中。
