# SCI 一区投稿行动计划

> 目标：基于 CogniCAE 的 AI CAD 推理管线，6 个月内完成 SCI 一区投稿
> 身份：硕士在读 | 方向：AI CAD 推理（2D 工程图纸 → 3D BRep STEP）

---

## 一、你的核心创新点（已具备）

经过代码分析，你的项目**不是简单的工程集成**，而是有一个完整的、有学术价值的研究管线：

### 1. 基于 VLM 的 2D→3D CAD 重建（核心创新）
- 使用 **Qwen3.5-9B**（90 亿参数视觉语言大模型）读取 2D 工程图纸
- LoRA 微调（r=8, alpha=16），参数高效，仅训练 ~0.1% 参数
- 任务：从幕墙多视图工程图纸重建完整 3D BRep 实体模型

### 2. 自定义 BRep 序列化表示（表示创新）
- 自定义 7 个特殊 token：`<ms> <me> <fs> <fe> <fn> <ln> <ac>`
- 14-bit 均匀量化：坐标 [-8000,8000]mm → [0,16383]，步长 0.977mm
- 法线 [-1,1] → [0,16383]
- 将 BRep 拓扑（面、直线边、圆弧边、法线）编码为纯文本序列
- 直接输出工业标准 STEP 格式（非 mesh），可导入 SolidWorks/CATIA

### 3. 端到端闭环验证
- 完整管线：STEP → JSON → 序列编码 → 模型训练 → 推理 → 解码 → STEP
- `validate_roundtrip.py` 闭环精度验证
- `evaluate.py` 自动化评估

### 4. 真实工业应用场景
- 幕墙（Curtain Wall）CAD 逆向工程
- 颜色语义解析：黄色=可见边、绿色=隐藏边、蓝色=标注
- 完整客户端-服务器架构，可实际部署

---

## 二、可投期刊（按推荐顺序）

| 期刊 | 出版社 | IF (约) | 分区 | 审稿周期 | 推荐理由 |
|------|--------|---------|------|----------|----------|
| **Automation in Construction** | Elsevier | ~10.0 | Q1 | 3-6月 | 幕墙=建筑方向，VLM+CAD 高度契合 |
| **Engineering Applications of AI** | Elsevier | ~7.5 | Q1 | 3-5月 | AI 工程应用，完美匹配 |
| **Advanced Engineering Informatics** | Elsevier | ~5.0 | Q1 | 3-4月 | 工程信息学，CAD+AI |
| **Computer-Aided Design** | Elsevier | ~4.0 | Q2 | 2-4月 | CAD 领域顶刊，社区认可度极高 |
| **Journal of Computing and Information Science in Engineering** | ASME | ~3.5 | Q2 | 2-3月 | 快速审稿，工程计算 |

**策略建议**：主投 *Automation in Construction*（建筑+AI，最对口且 IF 最高），备选 *Engineering Applications of AI*。

---

## 三、6 个月行动计划

### 第 1 个月：文献调研 + 方法形式化

**文献调研（2周）**

必读方向：
- 2D 工程图纸理解（engineering drawing understanding）
- 3D CAD 模型重建（CAD model reconstruction, BRep reconstruction）
- VLM 在工程领域的应用（vision-language model for engineering）
- CAD 序列化表示（CAD sequence representation, DeepCAD, SkexGen, CAD2Sketch）

关键对比基线：
- **DeepCAD** (Wu et al., 2021) — CAD 操作序列生成
- **SkexGen** (Xu et al., 2022) — 自回归 CAD 生成
- **CLIP-Forge** (Sanghi et al., 2022) — 文本到 CAD
- **SECAD-Net** (Li et al., 2022) — 自监督 CAD 重建
- **CAD2Sketch** (Para et al., 2021) — CAD 到草图

搜索关键词：`"2D engineering drawing" "3D reconstruction" "BRep" "LLM" "VLM" "STEP"`
数据库：Google Scholar, Scopus, Web of Science

**方法形式化（2周）**

将方法写成数学形式，明确论文的 problem formulation：
```
输入:  I ∈ R^{H×W×3}  (2D工程图纸，含三视图+3D预览)
输出:  S = {s_1, s_2, ..., s_T}  (BRep 标记序列)
       → M = (V, E, F)  (3D BRep 实体模型 → STEP 文件)
```

形式化你的贡献：
1. BRep 序列化方案：定义编码函数 `E: BRep → TokenSequence` 和解码函数 `D: TokenSequence → BRep`
2. 量化误差分析：14-bit 量化下坐标/法线的理论误差上界
3. VLM 微调策略：LoRA 适配的公式化描述

---

### 第 2-3 个月：实验 + 消融研究

这是最关键的阶段，你需要补**至少 5 类实验**：

#### 实验 1：主实验结果（已有数据可整理）
- 测试集上的重建精度（已有 `evaluate.py`，需整理成 LaTeX 表格）
- 指标：坐标误差 (mm)、法线角度误差 (°)、拓扑有效性 (%)
- 与至少 2-3 个基线的对比

#### 实验 2：量化位数消融（补充运行）
```
q = 8, 10, 12, 14, 16
→ 报告每种量化精度下的重建误差和 token 序列长度
→ 证明 14-bit 是最优权衡
```

#### 实验 3：模型规模消融
- Qwen2.5-VL 7B vs Qwen3.5-9B vs (若有资源) Qwen2.5-VL 3B
- LoRA rank: r=4, 8, 16, 32
- 证明当前配置的合理性

#### 实验 4：数据类型消融
```
- 完整输入（三视图+3D预览）
- 仅三视图（去掉3D预览）
- 仅前视图
- 无颜色语义（灰度图）
→ 证明颜色语义和多视图的必要性
```

#### 实验 5：鲁棒性分析
- 不同图纸质量（清晰/模糊/部分遮挡）
- 不同模型复杂度（简单零件/中等装配体/复杂幕墙单元）
- 失败案例分析（分类错误类型：面丢失/边错位/拓扑不封闭）

---

### 第 4 个月：论文写作

**论文结构（标准 SCI 格式）**

```
1. Introduction
   - 幕墙 CAD 逆向工程的工业需求
   - 现有方法局限（人工重绘效率低、传统算法泛化差）
   - 本文贡献（3点）

2. Related Work
   2.1 CAD Model Reconstruction
   2.2 Vision-Language Models for Engineering
   2.3 CAD Sequence Representation

3. Method
   3.1 Problem Formulation
   3.2 BRep Sequence Representation（量化方案+token设计+理论误差界）
   3.3 Dataset Construction（数据准备+预处理+序列编码）
   3.4 VLM Fine-tuning（模型架构+LoRA+训练细节）

4. Experiments
   4.1 Experimental Setup（数据集规模/划分/硬件/超参）
   4.2 Main Results（与基线对比）
   4.3 Ablation Studies（5组消融）
   4.4 Qualitative Analysis（可视化案例+失败分析）
   4.5 Real-world Deployment（CogniCAE 客户端集成）

5. Discussion
   - 方法的适用边界
   - 量化误差对下游应用的影响
   - 与工业 CAD 软件的互操作性

6. Conclusion
```

**写作工具建议**：
- LaTeX 模板：Elsevier 标准模板
- 图表：matplotlib/seaborn + 论文级美观
- 参考文献：Zotero + BibTeX
- 英文润色：Grammarly + DeepL Write + 导师审阅

---

### 第 5 个月：打磨 + 内审 + 投稿

- 第 1-2 周：给导师和实验室同学看，收集反馈
- 第 3 周：根据反馈修改
- 第 4 周：格式检查（页数/图表分辨率/参考文献格式）+ 投稿

投稿前检查清单：
- [ ] 所有公式编号正确且引用一致
- [ ] 所有图表清晰（300dpi 以上）
- [ ] 参考文献覆盖近 3 年主要工作
- [ ] 补充材料完整（代码仓库链接、更多可视化结果）
- [ ] Cover letter 写好（强调创新性和与期刊的匹配度）
- [ ] 作者信息和通讯作者确认

---

## 四、你现在需要做的 5 件事

### 1. 整理数据集统计（今天）
运行以下命令，搞清楚数据规模：
- 总样本数、训练/验证/测试划分
- Token 长度分布
- 模型复杂度分布（面数/边数）
- 输出数据统计表（用于论文 Dataset 一节）

### 2. 运行一次完整评估（本周）
```bash
python evaluate.py --test_json test.json --q 14
```
拿到评估报告，这是你的 baseline 结果。

### 3. 补消融实验（第 2-3 个月的核心工作）
- 量化位数消融（修改 `--q` 参数）
- 数据类型消融（修改推理图片的预处理）
- 模型规模消融（换不同基座模型）

### 4. 查找对比基线（本周开始）
- 找 2-3 篇最近的相关论文，复现或直接比较
- 至少要有：一个传统方法基线 + 一个深度学习基线

### 5. 和导师讨论（本周）
带上这份计划 + 初步实验数据，确认：
- 投稿目标期刊
- 是否需要合作者（比如有经验的博士后帮忙改论文）
- 数据是否需要补充

---

## 五、避坑指南

1. **不要声称通用 CAD 重建** —— 你做的幕墙领域，泛化到所有 CAD 场景很难。限定在 curtain wall/architectural CAD 反而让你的贡献更清晰。

2. **量化误差要诚实** —— 0.977mm 的精度对幕墙来说够了，对精密机械可能不够。在 Discussion 里坦诚讨论。

3. **不要忽视拓扑有效性** —— 重建的面是否封闭成 solid？这是 CAD 领域最看重的指标。

4. **对比基线别只比精度** —— BRep 重建比 mesh 重建难得多，找到真正的 apples-to-apples 比较。

5. **代码要开源** —— 匿名 GitHub 仓库，投稿时提供链接。审稿人越来越看重可复现性。

6. **One more thing** —— 如果你能在实验结果中发现一个"反直觉但合理"的现象并解释清楚，论文质量和引用率会大幅提升。好好分析失败案例。

---

## 六、时间线总览

```
月份    核心任务            里程碑
─────────────────────────────────────
5月     文献调研+形式化     完成 Related Work 草稿
6月     消融实验(1-3)      获得全部实验数据
7月     消融实验(4-5)+写作  完成初稿
8月     打磨+内审          终稿就绪
9月     投稿               收到 manuscript number
10月+   等审稿/修改         根据审稿意见修订
```

---

> **一句话总结**：你的项目核心创新（VLM+BRep序列化+幕墙CAD逆向工程）具有 SCI 一区的潜力。关键是把方法形式化、实验做全面、论文写扎实。6 个月很紧但可行，前提是从现在就开始行动。
