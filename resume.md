# 简历 — CAD/图形学开发工程师

---

**基本信息**

- 📧 email@example.com  |  📱 138-xxxx-xxxx  |  🔗 github.com/username
- 📍 城市  |  🎓 XX大学 · 机械工程/计算机 硕士 (2027届)
- **求职意向：** CAD 软件开发 / 几何引擎开发 / 图形学工程师  |  研二，可实习

---

## 项目经验

### CogniCAE — 幕墙 CAD 智能重建与钣金展开系统
**核心开发者（独立负责架构设计到部署）** | 2024.09 – 至今

- 从零构建 C++ 桌面 CAD 应用（~20K 行代码），基于 **Qt 5.14 + OpenCASCADE 7.5.0 + OpenGL 3.3 Core**，支持 STEP/IGES/STL/BREP/GLTF 多格式导入导出与 3D 可视化
- 实现 **GPU 颜色编码拾取系统**：基于 PickingFBO 离屏渲染 + 面/边 ID 编码，支持点选、框选、套索选择，单帧拾取延迟 <1ms
- 设计 **LOD 动态细节层次管理器**，根据相机距离自适应调整渲染精度，支持线框/着色/混合三种渲染模式
- 开发 **SceneGraph 装配体层级树**，基于访问者模式实现 JSON 反序列化到 OCC 拓扑结构的双向映射
- 集成 **钣金展开子模块**（静态库），基于 Eigen3 + libonestep 实现一步展开算法，输出 DXF 二维展开图
- 项目采用 CMake 构建，MSVC 编译，模块化分层架构（10 个独立模块），完整客户端-服务器推理管线

### CurtainWall2STEP — 2D 工程图纸到 3D BRep STEP 重建
**独立研究（SCI 一区投稿中）** | 2025.01 – 至今

- 构建 **CurtainWall2STEP-10K** 开源数据集：1 万对幕墙工程图纸→STEP 模型，按项目级划分 train/val/test，标注难度等级
- 设计 **Vertex+Edge 拓扑显式 BRep 序列化方案**：自定义 15 个特殊 token，14-bit 均匀量化（坐标精度 0.977mm，范围 ±8000mm），将三维 BRep 拓扑编码为 LLM 可生成的文本序列
- 基于 **Qwen3.5-9B VLM** 实现 2D→3D 重建：LoRA 微调（r=8, alpha=16），bf16 混合精度训练，仅训练 ~0.1% 参数
- 开发 **解码后验证 + 重试机制**：对生成序列做拓扑合法性检查，不合法时自动重试
- 实现 **拓扑感知几何修复模块**：端点捕捉 → 共面投影 → sewing 缝合 → ShapeFix 修复，将离散边集还原为封闭 BRep Solid
- 搭建 **FastAPI 推理服务**（上传→异步推理→WebSocket 通知→STEP 下载），与 C++ 客户端通过 HTTP/WebSocket 通信
- 建立完整 **Benchmark 评估体系**：坐标 RMSE、法线角度误差、free edge 数、STEP 生成成功率、下游钣金展开成功率

### BRep 序列编解码器 + 闭环验证管线
**独立开发** | 2025.02 – 2025.03

- 实现 BRep → Token Sequence 编解码：顶点去重与 canonical ordering（坐标字典序），有向边环表示（+eid/-eid 区分方向），面按法线+中心点排序
- 14-bit 均匀量化的理论误差分析：坐标最大误差 0.977mm，法线角度最大误差 0.007°
- 开发全自动闭环验证脚本：STEP→JSON→序列编码→解码→STEP，对比重建误差

---

## 技术技能

| 类别 | 技能 |
|------|------|
| 编程语言 | C++17, Python, GLSL, CMake |
| CAD 内核 | OpenCASCADE 7.5, STEP/IGES/BREP/STL/GLTF, cadquery, BRep 拓扑操作, ShapeFix/Healing |
| 图形渲染 | OpenGL 3.3 Core, Shader 编程, FBO/离屏渲染, GPU Picking, LOD 管理 |
| UI 框架 | Qt 5.14 (Widgets/OpenGL/Network/WebSockets) |
| 深度学习 | PyTorch, LoRA/PEFT, VLM 微调 (Qwen), Unsloth, bf16 混合精度训练 |
| 数学库 | Eigen3, 计算几何, 数值优化 |
| 后端/部署 | FastAPI, HTTP/WebSocket, 多线程, 异步推理 |
| 工具链 | Git, MSVC 2017, CMake, Linux 服务器运维 |

---

## 学术产出

1. **CurtainWall2STEP: Vision-Language Model for 2D Engineering Drawing to Explicit BRep STEP Reconstruction**
   Author, et al. — *Target: Automation in Construction (JCR Q1, IF~10) — In Preparation, 2025*

2. **CurtainWall2STEP-10K: A Large-Scale Benchmark Dataset for Architectural CAD Reverse Engineering**
   Author, et al. — *Open-source dataset, 10,000 pairs — To be released, 2025*

---

## 教育背景

**XX大学 · 机械工程/计算机 硕士** | 2024.09 – 2027.06 (预期)
- 研究方向：CAD 逆向工程、几何深度学习、视觉语言模型
- GPA: X.X/4.0

**XX大学 · 机械工程/计算机 学士** | 2020.09 – 2024.06

---

## 荣誉与竞赛

- （根据实际情况填写）

---

## 其他

- **英语：** CET-6，可流畅阅读英文文献与撰写技术文档
- **开源：** 独立维护 CogniCAE 项目（~20K 行 C++ + ~3K 行 Python）
- **自我评价：** 能独立完成从算法设计、系统架构到工程落地的全流程开发；对 CAD 几何引擎和图形渲染有强烈热情
