# CogniCAE 项目架构

## 概述

CogniCAE 是一个 Windows 桌面 CAD/CAE 应用，基于 C++17 开发，使用 Qt5 做 UI、OpenCASCADE 7.5.0 做 CAD 内核、OpenGL 3.3 Core 做 3D 渲染。核心功能包括：3D CAD 模型查看与交互、AI 驱动的 CAD 模型推理、钣金展开。

---

## 模块分层

```
┌─────────────────────────────────────────┐
│              main.cpp (入口)              │
├─────────────────────────────────────────┤
│          app/ 应用层 (CogniCAE)           │
├──────┬──────┬──────┬──────┬─────────────┤
│  ui/ │render│pick- │ lod/ │   net/      │
│ 视口 │  /   │ ing/ │ LOD  │  网络推理    │
│ 面板 │ 渲染 │ 拾取 │ 管理 │             │
├──────┴──────┴──────┴──────┴─────────────┤
│          scene/ 场景层 (SceneGraph)       │
├─────────────────────────────────────────┤
│    model/ 模型数据层 (ModelIO + MeshDB)   │
├─────────────────────────────────────────┤
│  SheetFlatten/ 钣金展开子模块 (静态库)    │
├─────────────────────────────────────────┤
│   OpenCASCADE 7.5  │  Qt 5.14  │ OpenGL  │
└────────────────────┴───────────┴─────────┘
```

---

## 各模块职责

### 1. 入口 (`main.cpp`)
- 初始化 QApplication，设置 OpenGL 3.3 Core Profile
- 创建 CogniCAE 主窗口并启动事件循环

### 2. 应用层 (`app/`)
| 文件 | 职责 |
|------|------|
| `CogniCAE.h/.cpp` | 主窗口 QMainWindow，管理菜单、工具栏、Dock 面板、模型导入、AI 推理、钣金展开 |
| `AppState.h` | 应用状态管理 |

### 3. UI 层 (`ui/`)
| 文件 | 职责 |
|------|------|
| `GLViewport` | QOpenGLWidget 3D 视口，集成 GLRenderer + PickingSystem + SelectionManager + LODManager |
| `ModelTreeWidget` | 装配体层级树形控件 |
| `PropertyPanel` | 选中面/边的属性展示面板 |
| `DxfCanvas` | DXF 二维图形绘制画布 |
| `DxfViewerDialog` | DXF 查看对话框 |

### 4. 渲染层 (`render/`)
| 文件 | 职责 |
|------|------|
| `GLRenderer` | 主渲染器，支持 Normal/Wireframe/Shaded 模式，管理 FBO 渲染流程 |
| `ShaderManager` | OpenGL 着色器程序管理（面着色、边着色、拾取着色） |
| `MeshBuffer` | GPU 网格数据缓冲（VAO/VBO），管理面/边几何数据上传 |
| `FBO` / `PickingFBO` | 离屏帧缓冲，PickingFBO 用颜色编码面 ID/边 ID 实现 GPU 拾取 |
| `CameraController` | 轨道相机（Orbit/Pan/Zoom），基于 Arcball 实现 |

### 5. 拾取层 (`picking/`)
| 文件 | 职责 |
|------|------|
| `PickingSystem` | GPU 拾取引擎，渲染颜色编码的 FBO 后读回像素判断命中的面/边 |
| `SelectionManager` | 选中的面/边集合管理，支持单选、多选、装配体选择模式 |
| `LassoSelector` | 套索多边形区域选择 |

### 6. LOD 层 (`lod/`)
| 文件 | 职责 |
|------|------|
| `LODManager` | 细节层次管理，根据相机距离动态调整渲染精度 |

### 7. 场景层 (`scene/`)
| 文件 | 职责 |
|------|------|
| `SceneGraph` | 从 ModelIO 输出的 JSON 构建装配体层级树 |
| `SceneNode` | 场景节点基类（Shape / Face 子类型） |
| `AssemblyNode` | 装配体节点，包含子节点列表 |
| `ISceneVisitor` | 访问者模式接口，用于遍历场景树 |

### 8. 模型/数据层 (`model/`)
| 文件 | 职责 |
|------|------|
| `ModelIO` | 基于 OCC 的 CAD 文件读写（STEP/IGES/STL/BREP/GLTF），继承 BaseIO |
| `BaseIO` | 基类，提供 JSON 序列化、颜色管理、层级结构导出 |
| `MeshDB` | 内存网格数据库，存储所有面的 FaceData 和边的 EdgeEntry，维护包围盒和 ID 映射 |
| `FaceData` / `FaceGroup` | 面几何数据（顶点、法线、索引、颜色） |
| `StepReader` | STEP 文件专用读取器 |
| `StpIO` / `IgsIO` | STEP/IGES 解析辅助 |
| `GeoAPIUtil` / `FaceDataExtractor` | OCC 几何数据提取工具 |
| `GTree` / `TreeLabel` | 几何树结构，用于组织面层级 |
| `tcl_5.0.6/` | Tree Container Library，通用树容器 |
| `jsoncpp/` | 内置 JSON 解析库 |

### 9. 网络层 (`net/`)
| 文件 | 职责 |
|------|------|
| `CadInferenceClient` | AI CAD 推理 HTTP 客户端：上传图片 → 轮询任务状态 → 下载推理结果 STEP 文件 |

### 10. SheetFlatten 子模块 (`SheetFlatten/`)
静态库，负责钣金展开功能：
| 文件 | 职责 |
|------|------|
| `SheetFlattenCore` | 展开核心算法 |
| `SheetFlattenProcess` | 展开流程调度 |
| `SheetFlattenFitting` | 曲面拟合 |
| `SheetFlattenOnestep` | 一步展开法实现 |
| `SheetFlattenEdgeData` | 边数据处理 |
| `DxfCore/` | DXF 文件写入库 |
| `DxfRead/` | DXF 文件读取库 |
| `eigen3/` | Eigen 线性代数库（bundled） |
| `OneStep/` | libonestep.dll 预编译展开引擎 |

---

## 外部依赖

| 依赖 | 版本 | 用途 |
|------|------|------|
| OpenCASCADE | 7.5.0 | CAD 几何内核：建模、数据交换、网格化、可视化 |
| Qt | 5.14.2 | UI 框架 + OpenGL 封装 + 网络通信 |
| OpenGL | 3.3 Core | GPU 渲染 |
| Eigen | 3.x (bundled) | 线性代数计算 |
| jsoncpp | bundled | JSON 解析 |
| libonestep | prebuilt | 钣金一步展开引擎 |

---

## 核心数据流

### 模型导入流程
```
用户打开文件 → CogniCAE::LoadStepFile()
  → ModelIO::Read() [OCC 解析 CAD 文件]
  → BaseIO::GetJson() [导出 JSON 装配树]
  → MeshDB::Populate() [提取面/边数据，三角剖分]
  → SceneGraph::Populate() [构建层级树]
  → GLViewport::LoadScene()
    → GLRenderer::LoadScene() [上传 GPU 缓冲]
```

### 拾取交互流程
```
鼠标移动/点击 → GLViewport 事件
  → PickingSystem::RenderPickingPass() [FBO 颜色编码渲染]
  → PickingSystem::QueryPoint(x,y) [读回像素颜色 → 面 ID]
  → SelectionManager 更新选中状态
  → 信号通知 ModelTreeWidget / PropertyPanel 更新
```

### AI 推理流程
```
用户选择图片 → CadInferenceClient::predict()
  → HTTP POST 上传图片 → 获取 taskId
  → QTimer 轮询任务状态
  → 完成后下载 STEP 数据
  → 信号 OnStepReady → 导入 STEP 模型
```

### 钣金展开流程
```
用户触发展开 → CogniCAE::OnFlattenSheet()
  → SheetFlattenCore [OCC 面分析 + 展开计算]
  → libonestep [一步展开]
  → DxfCore [输出 DXF 文件]
  → DxfCanvas 预览
```
