# CogniCAE — OpenGL 3.3 重构集成指南

## 文件结构总览

```
CogniCAE/
├── CMakeLists.txt
├── main.cpp
├── INTEGRATION.md
│
├── app/
│   ├── AppState.h / .cpp          # 全局单例：持有 ModelIO / MeshDB / SceneGraph
│   ├── CogniCAE.h / .cpp          # Qt MainWindow：菜单、Dock、信号路由
│
├── model/
│   ├── FaceGroup.h                # FaceData / GPUVertex 纯数据结构（零 OCC 依赖）
│   ├── MeshDB.h / .cpp            # OCC → GPU 数据转换，法线计算，AABB
│   └── ModelIO/
│       ├── ModelIO.h / .cpp       # ← 你的现有 OCC 封装（原样保留）
│       ├── StepReader.h / .cpp    # 薄适配层：调用 ModelIO → 填充 MeshDB
│
├── render/
│   ├── ShaderManager.h / .cpp    # 内嵌 GLSL 3.3，编译/链接/uniform 辅助
│   ├── MeshBuffer.h / .cpp       # 全场景单 VAO/VBO/EBO 上传与 DrawCall
│   ├── FBO.h / .cpp              # 通用 Framebuffer 封装
│   ├── PickingFBO.h / .cpp       # ID Buffer 离屏 FBO：O(1) 拾取核心
│   ├── CameraController.h / .cpp # Orbit/Pan/Zoom-to-cursor/防抖/LOD信号
│   └── GLRenderer.h / .cpp       # 4-Pass 帧序列调度器
│
├── scene/
│   ├── SceneNode.h / .cpp        # 场景图基类
│   ├── ISceneVisitor.h           # AssemblyNode / MeshNode / Visitor 接口
│   └── SceneGraph.h / .cpp       # 场景树，Populate(MeshDB) 入口
│
├── picking/
│   ├── SelectionManager.h / .cpp # Hover/单选/Ctrl多选 状态机（零 GPU 写入）
│   ├── PickingSystem.h / .cpp    # 调度 Picking Pass，QueryPoint/QueryRegion
│   └── LassoSelector.h / .cpp   # 框选橡皮筋 + FBO 区域读取
│
├── lod/
│   └── LODManager.h / .cpp       # Orbit/Zoom 信号驱动 FULL/COARSE 切换
│
└── ui/
    ├── GLViewport.h / .cpp       # QOpenGLWidget：所有鼠标路由 + 渲染触发
    ├── ModelTreeWidget.h / .cpp  # 左侧树：3D ↔ Tree 双向联动
    └── PropertyPanel.h / .cpp   # 右侧属性面板
```

---

## 集成步骤

### 1. 复制你的 ModelIO 代码

将你原有的 `ModelIO.h` / `ModelIO.cpp`（以及 jsoncpp 依赖）放入：

```
model/ModelIO/ModelIO.h
model/ModelIO/ModelIO.cpp
```

**不需要修改任何代码**。新架构通过 `MeshDB::Populate(ModelIO&)` 调用
`io.GetFaceMap(faceMap)` 读取你的 `NCollection_IndexedDataMap<int, FaceProperty>`。

确认你的 `FaceProperty` 结构体包含：
```cpp
struct FaceProperty {
    std::vector<double> points;       // xyz 顶点，3 个一组
    std::vector<int>    elements;     // 三角形索引，3 个一组
    std::vector<EdgeProperty> edgeProperties;
    double red, green, blue;          // [0, 255]
};
```

如果字段名有差异，只需修改 `model/MeshDB.cpp` 里的 `Populate()` 函数，
其余所有文件均不涉及 OCC。

### 2. CMakeLists.txt 配置

```cmake
# 指向你的 OCC 安装目录
set(OpenCASCADE_DIR "C:/OpenCASCADE-7.x.x/cmake")
# 或者
set(CMAKE_PREFIX_PATH "C:/OpenCASCADE-7.x.x")
```

如果你的项目原来用 `target_link_libraries` 链接了 jsoncpp，继续保留。

### 3. 构建验证

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

首次运行后在 Qt 的输出窗口确认：
```
[GLViewport] OpenGL 3.3.0 ...
[GLRenderer] Init OK 1440 x 900
[SceneGraph] Populated N faces
[GLRenderer] Scene loaded: M triangles, K vertices
```

---

## 关键设计说明

### ID Buffer 拾取

`PickingFBO` 用一个与视口等大的隐藏 FBO，把每个三角形的 `FaceID` 编码
为 RGB 颜色渲染进去。鼠标事件时仅调用 `glReadPixels(x, y, 1, 1)`，
O(1) 得到 FaceID，完全不做 CPU 端射线求交。

```
FaceID → R = (ID >> 16) & 0xFF
         G = (ID >>  8) & 0xFF
         B =  ID        & 0xFF
解码：   ID = R<<16 | G<<8 | B
```

ID 0（黑色像素）= 背景/未命中。你的 FaceID 必须从 1 开始，或在 MeshDB 里
做偏移（当前代码直接使用 OCC 返回的 FaceID，确认它不为 0 即可）。

### 颜色高亮：零 GPU 写入

与原 VTK 方案（`m_allFaceColors->Modified()`）不同，新方案的高亮完全通过
shader uniform 实现：

```glsl
uniform uint uHoverID;
uniform uint uSelectID;
uniform int  uSelectCount;
uniform uint uSelectIDs[64];   // 最多 64 个多选面
```

每帧只需设置几个 uniform，**VBO 数据从不修改**，GPU 完全无需回读/上传。

### LOD 边线隐藏

```
CameraController::ZoomStarted  →  LODManager::OnZoomStarted
                                →  LODManager::QualityChanged(COARSE)
                                →  GLRenderer::Render 跳过 EdgePass
CameraController::ZoomStopped  →  300ms 后恢复 FULL，补画边线
```

Orbit（中键旋转）同理，旋转期间自动隐藏边线，松手立刻恢复。

### Orbit Pivot：深度缓冲反投影

`GLViewport::PickPivotPoint` 先读深度缓冲获取真实 3D 击中点，
射空时 fallback 到焦平面上的虚拟点，与 HyperMesh 行为一致。

---

## 常见问题

| 现象 | 原因 | 解决 |
|---|---|---|
| 屏幕全黑 | GL 3.3 Context 创建失败 | 检查显卡驱动，确认 `QSurfaceFormat::setDefaultFormat` 在 `QApplication` 之后 |
| 拾取始终返回 0 | PickingFBO 未渲染 / ID 全为 0 | 检查 FaceID 从 1 开始；确认 `RenderPickingPass` 被调用 |
| 选中色不出现 | Shader 链接失败 | 查看 Qt 控制台 `[Shader] Phong compile error` 输出 |
| 边线 Z-fighting | `glPolygonOffset` 值不够 | 调大 `RenderMainPass` 里的 offset 参数到 `(2.0f, 2.0f)` |
| 多选超过 64 个面 | Shader uniform 数组大小限制 | 改为用 TBO (Texture Buffer Object) 存储选集（GL 3.3 支持） |
