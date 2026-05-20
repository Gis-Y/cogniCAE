# 面向建筑幕墙工程图的 DWG 语义规范化与视觉语言 BRep 壳/曲面重建方法

## 摘要

建筑幕墙工程图通常包含板件展开图、局部构造图、尺寸标注、辅助视图和线框预览，其目标模型往往不是封闭实体，而是由开放面片、边界边和局部曲面组成的 BRep 壳/曲面模型。现有图像到 CAD 重建方法多面向机械零件、标准三视图或封闭实体，对建筑行业 DWG 图纸中的项目差异、图层命名差异、颜色语义差异和尺寸标注表达差异关注不足。直接将原始 DWG 图元输入模型，容易使模型学习到项目特定的制图习惯，而不是稳定的几何和工程语义。为此，本文提出一种面向建筑幕墙工程图的 DWG 语义规范化方法。该方法首先使用 ODA File Converter 将 DWG 文件统一转换为 DXF，然后解析图元、图层、颜色、尺寸、文本、圆弧和样条曲线等信息，并将其映射为统一的 semantic DWG vector。模型训练时不直接暴露原始 layer 名称，而是使用 visible、hidden、dimension、annotation、frame 和 other 等统一语义角色。随后，本文将 raster 图像与 semantic DWG vector 联合作为视觉语言模型输入，监督微调其生成拓扑显式的 VertexHP BRep 壳/曲面序列。实验设计采用 project split 与 random split 两种划分方式，并通过输入模态、DWG 语义组件和 prompt 目标消融评估方法有效性。本文旨在验证 DWG 语义规范化能否降低模型对项目特定制图格式的依赖，并提升建筑幕墙构件 BRep 壳/曲面重建的有效率、几何准确性和跨项目泛化能力。

**关键词：** 建筑幕墙；DWG 语义规范化；工程图理解；BRep 重建；视觉语言模型；CAD 自动建模

## 1. 引言

建筑幕墙构件的三维建模是幕墙设计、深化加工、工程算量和数字化交付中的关键环节。实际工程中，大量幕墙构件仍以二维工程图为主要交付形式。工程人员通常需要根据 DWG 图纸、局部节点图、尺寸标注和构造说明手工重建三维模型。这一过程不仅耗时，而且高度依赖建模人员对项目制图习惯和构造语义的理解。随着视觉语言模型和 CAD 生成模型的发展，如何从工程图自动生成可编辑 CAD 模型逐渐成为计算机视觉、工程图理解和计算机辅助设计交叉领域中的重要问题。

已有研究已经证明，深度模型可以从图像、点云或草图中生成 CAD 程序、建模序列或 BRep 表示。例如，DeepCAD 将 CAD 建模历史表示为类似自然语言的操作序列，CAD2Program 使用视觉语言模型从二维 CAD 图纸生成三维参数化模型，Img2CAD 和 Img2CADSeq 探索了从单张图像恢复可编辑 CAD 或 BRep 序列的方法。这些工作表明，CAD 生成不应仅停留在网格或点云层面，而应恢复具有编辑性的几何和拓扑结构。

然而，建筑幕墙工程图与标准机械三视图存在明显差异。首先，幕墙图纸并不总是严格表达一个封闭实体。许多构件对应的是板件展开面、开放曲面、局部构造面片或带边界边的壳模型。其次，幕墙工程图通常将多个视图和构造信息组合在同一张图中，包括展开图、局部节点、尺寸链、隐藏线、辅助线和线框预览。再次，不同项目的 DWG 制图规范差异显著。相同的工程语义可能使用不同的 layer 名称、颜色和线型表达；相同颜色在不同项目中也可能承担不同辅助意义。因此，直接将原始 DWG 图元或原始 layer 名称输入模型，可能会放大项目间格式差异，降低模型在 unseen project 上的泛化能力。

本文关注的问题不是简单地“提取 DWG 图元”，而是如何在训练前将 DWG 中不稳定的项目格式转换为稳定的工程语义表示。具体来说，本文使用 ODA File Converter 将 DWG 文件统一转换为 DXF，解析 DXF 中的 entity、layer table 和颜色继承关系，将 ByLayer 颜色还原为 effective color，并根据图元类型、颜色和 layer 语义将图元映射为 visible、hidden、dimension、annotation、frame 和 other 等统一角色。同时，本文恢复 DIMENSION 中的真实测量值，采样 SPLINE 曲线，使用起点/中点/终点表达 ARC，并采用 robust bbox 避免异常远端圆心拉爆坐标范围。最终，所有图元被编码为模型可读取的 semantic DWG vector。

本文的主要贡献包括：

1. 提出面向建筑幕墙工程图的 DWG 语义规范化方法，将项目间不一致的 layer、颜色、线型、尺寸和曲线表达转换为统一语义向量。
2. 构建 raster image + semantic DWG vector 的多模态训练输入，使视觉语言模型同时利用图像纹理与 DWG 几何/标注信息。
3. 将重建目标定义为 topology-explicit BRep shell/surface model，而不是默认 closed solid，使任务设定更符合幕墙构件的开放面片特征。
4. 设计 project split 与 random split 双评估协议，并通过输入模态、语义组件和 prompt 目标消融分析方法有效性。

## 2. 相关工作

### 2.1 图像和工程图到 CAD 生成

图像到 CAD 生成近年来受到广泛关注。CAD2Program 将二维 CAD drawing 作为视觉输入，并利用视觉语言模型生成三维参数化程序，证明了二维工程图可以作为 CAD 重建的重要输入来源。Img2CAD 提出 structured visual geometry，将图像中的结构线索转化为更适合 CAD 生成的中间表示。Img2CADSeq 进一步使用序列扩散模型从图像生成 CAD/BRep 序列，说明图像到可编辑 CAD 的研究正在从粗略几何恢复走向拓扑和序列建模。CAD-Coder 和 ICLR 2025 的 CAD code generation 工作则表明，经过 CAD 数据微调的视觉语言模型能够比通用多模态模型更稳定地输出可执行 CAD 程序。

这些方法与本文具有共同目标，即从视觉或图纸输入恢复可编辑 CAD 表达。但它们大多面向机械零件、标准视图、单物体图像或通用 CAD 数据集。建筑幕墙工程图更依赖项目制图规范，且图纸中的尺寸、线型、颜色和 layer 具有强工程语义。本文因此不只依赖 raster 图像，而是进一步引入经过语义规范化的 DWG vector。

### 2.2 CAD 序列建模与 BRep 表示学习

CAD 模型的核心价值在于可编辑性。DeepCAD 将 sketch 和 extrude 操作组织成自回归序列，为 CAD 生成提供了早期深度学习范式。Computer-Aided Design as Language 将 CAD 构造过程视为语言建模问题，进一步强化了 CAD 序列表示的研究方向。SkexGen 对草图拓扑、几何和拉伸操作进行解耦建模，说明 CAD 生成需要区分拓扑结构和几何参数。Fusion 360 Gallery 和 SketchGraphs 等数据集则为建模序列和草图约束学习提供了数据基础。

另一方面，BRep 表示直接描述 CAD 模型的面、边、点及其连接关系。UV-Net 将曲面和曲线映射到参数域，并结合拓扑图进行学习；BRepNet 使用 BRep 的 coedge 拓扑邻域进行消息传递；BrepGen 直接生成 BRep 的 faces、edges 和 vertices，并保持结构化拓扑。这些研究说明，CAD 生成不能只追求外形相似，还应恢复可编辑拓扑。本文输出采用 VertexHP v2 BRep 序列，显式包含 vertex table、edge table 和 face loops，以支持 STEP/BRep 转换和拓扑级评估。

### 2.3 逆向工程与多模态 CAD 重建

点云到 CAD 的逆向工程研究表明，三维重建的目标不应只停留在 mesh 层面。Point2Cyl 从点云中恢复 extrusion primitive，Point2CAD 从点云重建 CAD 模型，JoinABLe 研究参数化 CAD joints 的组装关系。近期 cadrille 和 DreamCAD 等工作进一步探索多模态输入、强化学习和可微参数曲面，以提升 CAD 重建的表达能力。这些工作与本文共同强调了 CAD reverse engineering 的结构化特征。

与点云或单图像场景相比，建筑幕墙工程图提供了更丰富的二维工程信息。DWG 中通常已经包含精确的线段、尺寸、圆弧和样条曲线。如果不利用这些矢量信息，只从 raster 图像学习，模型需要重新识别图元和标注；如果直接利用原始 DWG，则会受到项目格式差异影响。本文的语义规范化策略试图在二者之间取得平衡：保留 DWG 的几何精度，同时去除原始 layer/style 的不稳定表达。

### 2.4 工程图数字化与技术图纸矢量化

工程图数字化研究为本文提供了直接启发。Deep Vectorization of Technical Drawings 表明，技术图纸可以通过图像清理、图元预测和几何优化转化为 vector primitive 表示。Raster-to-Vector 和 Floor-SP 等建筑图纸研究强调，从 raster 图纸恢复线段、角点、连接关系和拓扑结构是 inverse CAD 的关键步骤。工程图符号检测和 P&ID 自动数字化研究进一步指出，复杂工程图中存在大量符号、文字、连接线和标注，其语义理解往往比单纯图像识别更困难。

本文与这些研究的区别在于，本文并不从图像中重新预测所有图元，而是利用 DWG 文件中已有的矢量信息。由于原始 DWG 仍包含 layer 命名、ByLayer 颜色、尺寸占位符、异常圆弧中心和项目绘图习惯等问题，本文在 ODA-DXF 转换后进行语义规范化，使图元表示更接近模型需要学习的工程语义。

## 3. 方法

### 3.1 任务定义

给定一张建筑幕墙工程图的 raster image 及其对应 DWG 文件，目标是生成一个可编辑、拓扑显式的 BRep shell/surface model。模型输出采用 VertexHP v2 序列，包含模型起止符、全局顶点表、全局边表和面环结构。与传统 closed solid reconstruction 不同，本文允许目标模型由开放曲面面片组成，面片之间可以存在边界边和非封闭拓扑。

### 3.2 ODA-DXF 统一转换

不同项目中的 DWG 文件可能由不同 CAD 软件版本生成，直接解析稳定性较差。本文使用 ODA File Converter 将 DWG 统一转换为 DXF，再使用 DXF 解析工具读取 entity、layer table 和 entity attributes。对于颜色为 256 的 ByLayer 图元，系统根据 layer table 解析其 effective color；对于显式颜色图元，则直接使用 entity color。该步骤使颜色语义在进入模型前被显式化，避免模型间接学习 CAD 内部继承规则。

### 3.3 语义角色规范化

原始 layer 名称不直接输入模型。系统根据 entity 类型、effective color 和 layer 语义，将图元映射为统一角色：

- visible：主轮廓、可见边和板件边界。
- hidden：隐藏线、背侧边、内侧线或构造参考线。
- dimension：尺寸线、角度标注和弧长标注。
- annotation：文本、说明和非尺寸标注。
- frame：图框、标题栏或辅助边界。
- other：无法稳定归类的其他图元。

这种处理的核心目的，是让模型学习“这是一条可见边”或“这是尺寸标注”，而不是学习“某项目中某个 layer 名字代表某种线”。这对于跨项目泛化尤其重要。

### 3.4 尺寸恢复与标注解析

尺寸标注是建筑幕墙图纸中最重要的工程信息之一。许多 DXF DIMENSION 的显示文本是占位符 `<>`，真实尺寸需要通过 `get_measurement()` 恢复。本文将原始文本为 `<>` 且成功恢复的尺寸标记为 `src=measured`，将显式数字文本标记为 `src=text`，将无法恢复的尺寸标记为 `src=placeholder`。此外，系统解析角度符号和弧长符号，将其归类为 angle 或 arc_len。尺寸值保留工程单位数值，不参与坐标归一化，以帮助模型学习板件跨度、偏移、缝隙和构造距离。

### 3.5 几何图元编码

本文将常见 DXF 图元编码为紧凑文本行。LINE 编码为起止点、方向和长度；POLYLINE/LWPOLYLINE 编码为闭合状态和点序列；SPLINE 采样为固定数量点，并标记为 sampled；ARC 使用起点、中点、终点和半径表达，避免将远端 center 纳入全局 bbox；TEXT/MTEXT/MULTILEADER 作为 annotation 信息保留。典型 semantic DWG vector 如下：

```text
<dwg>
L 1 <role> visible <p1> 1200 3400 <p2> 5600 3400 <dir> h <len> 1376
S 2 <role> hidden <pts> 1300 3300 1800 3500 2300 3700 <fit> sampled
D 3 <kind> linear <val> 1376 <src> measured <pos> 3400 3100 <p1> 1200 3400 <p2> 5600 3400
</dwg>
```

### 3.6 Robust BBox 坐标归一化

直接使用所有图元坐标计算 bbox 容易受到异常圆弧中心、远端参考线或图框的影响。一旦 bbox 被极端图元拉大，主要构件线段会在归一化后坍缩到很小区域，导致模型难以学习几何关系。本文使用 robust bbox 估计主要图元范围，并将坐标归一化到统一整数区间。ARC 的 center 不参与 bbox，改用起点、中点和终点参与范围估计。该策略旨在降低 collapsed line ratio，提高向量输入的几何稳定性。

### 3.7 多模态输入与 Prompt 设计

模型输入由 raster image 和 semantic DWG vector 组成。Prompt 明确说明输入为建筑幕墙工程图，可能包含展开图、局部构造图、尺寸标注、辅助视图和线框预览。任务描述为：

```text
Reconstruct an editable, topology-explicit BRep shell/surface model for the curtain wall panel or assembly. The target is not necessarily a closed solid and may consist of open surface faces with boundary edges.
```

Prompt 进一步说明 DWG block 已经被规范化为 canonical drawing semantics，模型应忽略原始 CAD layer 名称和项目特定绘图习惯。输出严格限制为 BRep sequence，避免模型输出解释性自然语言。

## 4. 实验设计

### 4.1 数据集与划分

本文数据集由建筑幕墙工程图、对应 DWG 文件和目标 BRep/STEP 表示组成。每个样本包含 raster image、semantic DWG vector、目标 VertexHP BRep 序列以及若干质量统计字段。为同时评估跨项目泛化能力和工程上限，本文构建两套划分：

- Project split：按项目划分训练集、验证集和测试集。测试项目在训练中不可见，用于评估 unseen project 泛化能力。
- Random split：在全部样本中随机划分训练、验证和测试集。该设置用于估计模型在相似图纸类型已出现于训练集后的工程上限。

论文主结果应以 project split 为主，random split 作为补充结果，以避免随机划分导致指标虚高。

### 4.2 对比方法

本文比较以下输入设置：

| 方法 | 输入 | 目的 |
|---|---|---|
| Raster only | 图像 | 视觉基线 |
| Raster + raw compact DWG | 图像 + 旧版 DWG primitive | 验证原始 DWG 是否有帮助 |
| Raster + semantic DWG | 图像 + 全量语义向量 | 验证语义规范化收益 |
| Raster + filtered semantic DWG | 图像 + 过滤语义向量 | 主方法 |
| Semantic DWG only | 仅语义向量 | 验证 DWG 信息独立贡献 |

其中 filtered semantic DWG 去除部分低价值或噪声图元，以减少上下文长度和无关图元干扰。raw compact DWG 与 semantic DWG 的对比用于区分“增加 DWG 信息”与“语义规范化”两种因素。

### 4.3 消融实验

本文设计四类消融实验。第一类是输入模态消融，比较 raster only、raw DWG、semantic DWG 和 filtered semantic DWG。第二类是语义组件消融，分别去掉 dimension recovery、role normalization、SPLINE sampling、robust bbox 和 primitive filtering。第三类是划分方式消融，比较 project split 与 random split。第四类是 prompt 目标消融，比较 closed solid prompt 与 shell/surface prompt。

这些消融实验能够回答三个核心问题：DWG 信息是否有用；语义规范化是否比直接输入原始图元更有效；建筑幕墙任务是否更适合使用 shell/surface 目标定义。

### 4.4 评价指标

本文使用几何、拓扑和工程有效性三类指标。几何指标包括 Chamfer distance、Hausdorff distance、bbox_xlen_error 和 bbox_ylen_error。拓扑指标包括 face count error、edge count error 和 vertex count error。工程有效性指标包括 valid decode rate、valid STEP/BRep conversion rate、shape valid rate 和 open-boundary shell/surface 合法率。

由于 CAD 生成中常出现长尾失败，平均 Chamfer 可能被少数异常样本显著拉高。本文建议同时报告 mean、median、p75、p90、p95 和 trimmed mean，并对高误差样本进行单独分析。

## 5. 结果与分析写法

正式实验完成后，主结果应首先报告 project split。若 Raster + filtered semantic DWG 在 valid STEP/BRep conversion rate、bbox error 和 Chamfer median 上优于 Raster only 与 Raster + raw compact DWG，则可以说明语义化 DWG 输入有效提升了跨项目泛化能力。Random split 结果应作为工程上限报告。如果 random split 明显优于 project split，说明模型对项目制图风格仍较敏感，也进一步证明 project split 是必要评价方式。

消融结果应重点分析各组件贡献。若去掉 dimension recovery 后 bbox_xlen_error 或 bbox_ylen_error 上升，说明恢复尺寸值有助于模型学习构件跨度和构造距离。若去掉 SPLINE sampling 后曲边样本误差上升，说明旧流程忽略 SPLINE 会损失关键曲线信息。若去掉 robust bbox 后 collapsed_line_ratio 上升或几何误差变大，说明异常图元确实会破坏坐标归一化。若去掉 role normalization 后 project split 下降明显，说明模型受益于统一语义角色，而不是原始 layer/style。

定性分析建议展示四类样本：第一类为 median case，代表模型的典型效果；第二类为 dimension-heavy case，展示尺寸恢复的作用；第三类为 spline-heavy case，展示曲线采样的作用；第四类为 failure case，分析视图混杂、尺度错误、拓扑错误或项目特定风格导致的问题。这样可以避免只展示成功案例，提高论文说服力。

## 6. 讨论

本文方法的核心思想是将 DWG 从“项目格式”转换为“工程语义”。对于建筑幕墙图纸，原始 DWG 文件虽然包含精确几何，但其表达方式高度依赖项目制图习惯。不同项目可能使用不同 layer 名称表示可见线、隐藏线和尺寸线；同一颜色可能在某些项目中表示尺寸，在另一些项目中表示辅助线。如果模型直接学习这些原始格式，训练过程会被无关差异干扰。语义规范化通过统一 role、恢复尺寸、采样曲线和稳定 bbox，使模型更接近学习真实构件几何关系。

本文与现有 image-to-CAD 方法的区别也体现在目标模型上。机械零件常以封闭实体为目标，而建筑幕墙构件常表现为开放壳、曲面板件或局部面片。若 prompt 默认要求 closed solid，模型可能倾向于补全不存在的厚度或封闭结构。将目标明确为 BRep shell/surface 可以降低这种误导，使输出更符合幕墙工程语义。

本文仍存在局限。首先，DWG 语义规范化依赖 ODA-DXF 转换质量和 DXF 解析完整性。其次，复杂节点图中可能存在大量非目标信息，当前 filtering 策略仍可能保留噪声。第三，BRep 序列较长，模型训练和推理成本较高。第四，跨项目泛化仍受数据覆盖度影响，特别是当测试项目包含训练集中未出现的图纸类型时，性能可能明显下降。未来可以引入图元选择模型、几何约束 reward、交互式修正和项目级自适应，以进一步提升工程可用性。

## 7. 结论

本文提出了一种面向建筑幕墙工程图的 DWG 语义规范化与视觉语言 BRep 壳/曲面重建方法。该方法使用 ODA-DXF 流程提取 DWG 信息，并将原始 layer、颜色、尺寸、样条曲线和几何图元统一映射为 semantic DWG vector。随后，将 raster image 与 semantic DWG vector 联合作为视觉语言模型输入，监督其生成拓扑显式的 VertexHP BRep shell/surface sequence。与直接使用 raster 图像或原始 DWG primitive 相比，该方法旨在减少项目间制图格式差异对训练的干扰，使模型更稳定地利用工程图中的几何和尺寸语义。

本文的研究意义在于，将建筑幕墙工程图这一非标准三视图场景纳入可编辑 CAD 重建研究，并将目标从 closed solid 扩展为 open shell/surface BRep。该设定更贴近实际幕墙工程建模需求，也为 DWG 工程图到可编辑 CAD 模型的自动化重建提供了一条可复现的技术路线。

## 参考文献

[1] X. Wang et al. CAD2Program: From 2D CAD Drawings to 3D Parametric Models. AAAI, 2025. https://ojs.aaai.org/index.php/AAAI/article/view/32858

[2] T. Chen et al. Img2CAD: Conditioned 3D CAD Model Generation from Single Image with Structured Visual Geometry. arXiv, 2024. https://arxiv.org/abs/2410.03417

[3] S. Tan et al. Img2CADSeq: Image-to-CAD Generation via Sequence-Based Diffusion. arXiv, 2026. https://arxiv.org/abs/2605.13293

[4] A. C. Doris et al. CAD-Coder: An Open-Source Vision-Language Model for CAD Code Generation. arXiv, 2025. https://arxiv.org/abs/2505.14646

[5] Generating CAD Code with Vision-Language Models for 3D Designs. ICLR, 2025. https://proceedings.iclr.cc/paper_files/paper/2025/hash/81a934cd364e18ea6fdeaf57a93c17d4-Abstract-Conference.html

[6] M. Kolodiazhnyi et al. cadrille: Multi-modal CAD Reconstruction with Online Reinforcement Learning. arXiv, 2025. https://arxiv.org/abs/2505.22914

[7] M. S. Khan et al. DreamCAD: Scaling Multi-modal CAD Generation using Differentiable Parametric Surfaces. arXiv, 2026. https://arxiv.org/abs/2603.05607

[8] M. Kim et al. BrepCoder: A Unified Multimodal Large Language Model for Multi-task B-rep Reasoning. arXiv, 2026. https://arxiv.org/abs/2602.22284

[9] R. Wu, C. Xiao, C. Zheng. DeepCAD: A Deep Generative Network for Computer-Aided Design Models. ICCV, 2021. https://www.cs.columbia.edu/cg/deepcad/

[10] K. Willis et al. Computer-Aided Design as Language. arXiv, 2021. https://arxiv.org/abs/2105.02769

[11] A. Seff et al. SketchGraphs: A Large-Scale Dataset for Modeling Relational Geometry in Computer-Aided Design. arXiv, 2020. https://arxiv.org/abs/2007.08506

[12] K. D. D. Willis et al. Fusion 360 Gallery: A Dataset and Environment for Programmatic CAD Construction from Human Design Sequences. ACM TOG, 2021. https://www.research.autodesk.com/publications/fusion-360-gallery/

[13] X. Xu et al. SkexGen: Autoregressive Generation of CAD Construction Sequences with Disentangled Codebooks. ICML, 2022. https://arxiv.org/abs/2207.04632

[14] X. Xu et al. BrepGen: A B-rep Generative Diffusion Model with Structured Latent Geometry. ACM TOG, 2024. https://brepgen.github.io/

[15] P. K. Jayaraman et al. UV-Net: Learning from Boundary Representations. CVPR, 2021. https://openaccess.thecvf.com/content/CVPR2021/html/Jayaraman_UV-Net_Learning_From_Boundary_Representations_CVPR_2021_paper.html

[16] J. G. Lambourne et al. BRepNet: A Topological Message Passing System for Solid Models. CVPR, 2021. https://arxiv.org/abs/2104.00706

[17] S. Koch et al. ABC: A Big CAD Model Dataset for Geometric Deep Learning. CVPR, 2019. https://openaccess.thecvf.com/content_CVPR_2019/html/Koch_ABC_A_Big_CAD_Model_Dataset_for_Geometric_Deep_Learning_CVPR_2019_paper.html

[18] K. D. D. Willis et al. JoinABLe: Learning Bottom-Up Assembly of Parametric CAD Joints. CVPR, 2022. https://openaccess.thecvf.com/content/CVPR2022/html/Willis_JoinABLe_Learning_Bottom-Up_Assembly_of_Parametric_CAD_Joints_CVPR_2022_paper.html

[19] Point2CAD: Reverse Engineering CAD Models from 3D Point Clouds. arXiv, 2023. https://arxiv.org/abs/2312.04962

[20] Point2Cyl: Reverse Engineering 3D Objects from Point Clouds to Extrusion Cylinders. arXiv, 2021. https://arxiv.org/abs/2112.09329

[21] V. Egiazarian et al. Deep Vectorization of Technical Drawings. arXiv, 2020. https://arxiv.org/abs/2003.05471

[22] C. Liu et al. Raster-to-Vector: Revisiting Floorplan Transformation. ICCV, 2017. https://openaccess.thecvf.com/content_iccv_2017/html/Liu_Raster-To-Vector_Revisiting_Floorplan_ICCV_2017_paper.html

[23] J. Chen et al. Floor-SP: Inverse CAD for Floorplans by Sequential Room-wise Shortest Path. ICCV, 2019. https://jcchen.me/floor-sp/

[24] Y. Li et al. Vectorization of Line Drawings via PolyVector Fields. ACM TOG, 2019. https://arxiv.org/abs/1801.01922

[25] Engineering Sketch Generation for Computer-Aided Design. arXiv, 2021. https://arxiv.org/abs/2104.09621

[26] E. Elyan, L. Jamieson, A. Ali-Gombe. Deep learning for symbols detection and classification in engineering drawings. Neural Networks, 2020. https://www.sciencedirect.com/science/article/pii/S0893608020301957

[27] L. Jamieson, C. F. Moreno-García, E. Elyan. A review of deep learning methods for digitisation of complex documents and engineering diagrams. Artificial Intelligence Review, 2024. https://link.springer.com/article/10.1007/s10462-024-10779-2

[28] Automatic Information Extraction from Piping and Instrumentation Diagrams. arXiv, 2019. https://arxiv.org/abs/1901.11383

[29] Digitize-PID: Automatic Digitization of Piping and Instrumentation Diagrams. arXiv, 2021. https://arxiv.org/abs/2109.03794

[30] Qwen2.5-VL Technical Report. arXiv, 2025. https://arxiv.org/abs/2502.13923

[31] LLaVA-OneVision. arXiv, 2024. https://arxiv.org/abs/2408.03326

[32] GPT-4o System Card. OpenAI, 2024. https://openai.com/index/gpt-4o-system-card/
