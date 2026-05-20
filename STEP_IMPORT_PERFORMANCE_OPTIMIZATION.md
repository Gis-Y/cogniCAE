# STEP 导入性能优化记录

## 背景

这轮优化的目标是提升 STEP 文件第一次加载速度。第一次加载不能依赖缓存，所以重点放在减少导入链路里的重复遍历、避免大对象拷贝、减少 UI 一次性构建成本，以及定位 OCCT 自身读取/转换阶段的耗时。

测试中主要关注两类模型：

- `D:/stepdata/waizoulang.step`：约 58590 faces，142265 edges。
- `D:/stepdata/Test_CheLunBiZheng.stp`：约 71081 faces，183272 edges。

## 总体结果

大模型 `Test_CheLunBiZheng.stp` 的总加载时间从最初约 `259573 ms` 降到最新约 `176946 ms`，减少约 `82627 ms`，整体提升约 `31.8%`。

最新一次大模型关键日志：

```text
[ImportTiming] ModelIO::ReadSTP::ReadFile: 26927 ms
[ImportTiming] ModelIO::ReadSTP::Transfer: 131887 ms
[ImportTiming] ModelIO::ReadSTP total: 162777 ms
[ImportTiming] BaseIO::Perform::Mesh: 12661 ms
[ImportTiming] BaseIO::Perform::BuildModelTreeAndFaceData: 687 ms
[ImportTiming] BaseIO::Perform::BuildFaceData cumulative: 440 ms
[ImportTiming] ModelIO::Perform: 13747 ms
[ImportTiming] MeshDB::Populate: 237 ms
[ImportTiming] ModelTreeWidget::Populate: 4 ms
[ImportTiming] GLViewport::LoadScene: 52 ms
[ImportTiming] CogniCAE::LoadStepFile total: 176946 ms
```

当前主要瓶颈已经转移到 OCCT 的 STEP 读取和转换阶段：

- `STEPCAFControl_Reader::Transfer()`：约 `131887 ms`
- `STEPCAFControl_Reader::ReadFile()`：约 `26927 ms`
- 网格化 `BRepMesh_IncrementalMesh`：约 `12661 ms`

应用层的模型树、SceneGraph、MeshDB、GPU 数据准备已经不是主要瓶颈。

## 已尝试和落地的策略

### 1. 增加 ScopeExit 阶段耗时日志

先加入 `ScopeExit` 计时工具，在每个导入阶段退出作用域时自动打印耗时。

涉及位置：

- `util/ScopeExit.h`
- `app/AppState.cpp`
- `app/CogniCAE.cpp`
- `model/ModelIO/ModelIO.h`
- `model/ModelIO/BaseIO.h`
- `render/MeshBuffer.cpp`

这样做的原因：

- 先建立基线，避免盲目优化。
- 即使某个阶段提前失败，也能看到失败前耗时。
- 后续每次修改都可以直接比较 `[ImportTiming]` 日志。

日志格式示例：

```text
[ImportTiming] ModelIO::Perform: 13747 ms
[ImportTiming] CogniCAE::LoadStepFile total: 176946 ms file=D:/stepdata/Test_CheLunBiZheng.stp faces=71081 edges=183272
```

这个策略本身不直接加速，但它帮助定位了真正的耗时来源。

### 2. 跳过 JSON 中转，直接从 ModelIO 树构建 SceneGraph

原链路是：

```text
ModelIO modelTree -> GetJson() -> JSON string -> Qt JSON parse -> SceneGraph
```

优化后改成：

```text
ModelIO modelTree -> SceneGraph::PopulateFromModelTree()
```

这样减少了一次 JSON 字符串构建、排序、内存分配和 Qt JSON 解析。

效果：

- `SceneGraph::PopulateFromModelTree` 在大模型上约 `51 ms`。
- 避免了 JSON 作为运行时主链路的一部分。

保留 JSON 的意义：

- JSON 仍可以作为调试或导出格式。
- 正常加载不再依赖 JSON 中转。

### 3. MeshDB 避免 FaceMap 大拷贝

原来 `ModelIO::GetFaceMap()` 会把 `idFacePropertyMap` 整体复制出来，然后 `MeshDB::Populate()` 再遍历复制结果。

优化后新增 const 引用访问接口，让 `MeshDB` 直接遍历原始 face map。

这样做的原因：

- 大模型 face 数量很多，`FaceProperty` 内含点、三角面、边等数据，整体复制代价高。
- 避免不必要的大对象拷贝，减少内存峰值和 CPU 时间。

效果：

- 大模型 `MeshDB::Populate` 保持在约 `200 ms` 级别。
- 这不是最大耗时点，但属于稳定收益。

### 4. 模型树 Face 节点懒加载

原来模型树一次性创建所有 Face 节点、颜色 icon、ID 列。对 5-7 万 face 的 STEP，这会明显卡 UI。

优化后：

- 初次加载只构建 Assembly / Component / Part 等上层结构。
- Face 节点在展开 Part 时再创建。

效果非常明显：

```text
优化前 ModelTreeWidget::Populate: 2756 ms
优化后 ModelTreeWidget::Populate: 4-14 ms
```

这样做的原因：

- 用户初次打开模型时更关心上层结构。
- Face 节点数量很大，但不是所有 Part 都会立刻展开。
- 懒加载可以把一次性 UI 阻塞拆散到实际交互时。

### 5. MeshBuffer 上传数据后台预构建

原来 OpenGL 加载阶段需要同步把 face 数据展开成渲染用的 CPU buffer。

优化后：

- 在导入后提前启动 `MeshBuffer::BuildUploadData`。
- `GLViewport::LoadScene` 时如果数据已经准备好，就直接上传。
- 如果还没准备完，只等待剩余时间。

日志示例：

```text
[ImportTiming] MeshBuffer::BuildUploadData: 62 ms
[ImportTiming] MeshBuffer::BuildUploadData wait: 58 ms
[ImportTiming] GLViewport::LoadScene: 52 ms
```

这样做的原因：

- CPU 端渲染数据整理可以和 UI 树构建等阶段重叠。
- 主线程尽量只做 OpenGL 上传和状态更新。

当前收益不算最大，因为 CPU buffer 构建本身已经只有几十毫秒，但它让渲染入口更稳定。

### 6. 精简 STEPCAFControl_Reader 读取模式

保留当前加载需要的能力：

```text
color=1
name=1
layer=1
```

关闭暂时不需要的附加数据：

```text
props=0
shuo=0
gdt=0
mat=0
view=0
```

这样做的原因：

- 当前模型树、颜色、名称仍依赖 color/name/layer。
- 属性、PMI/GDT、材质、视图等数据暂时没有用于主显示链路。
- 关闭这些模式可以减少 OCCT Transfer 时构造额外 XCAF 数据的成本。

效果：

- `Transfer` 有明显下降，但不同模型波动较大。
- 对 `waizoulang.step`，Transfer 曾从约 `26810 ms` 降到约 `23008 ms`。
- 对大模型，Transfer 仍是最大瓶颈，但已经有阶段性下降。

注意：

- `LayerMode` 暂时保留为开启，因为部分颜色或层级信息可能依赖 layer。
- 如果后续要继续压缩 Transfer，可以做一个可配置的 fast mode 来测试 `layer=0`，但需要同时验证颜色和模型树是否仍正确。

### 7. 合并和优化 BaseIO 遍历逻辑

`BaseIO::Perform()` 里原来存在多次重复遍历 face/edge 的情况。优化方向是把可合并的数据准备放到同一轮或相邻阶段里完成。

已做的优化包括：

- `GetEdgeType()` 不再维护 `map<int, set<int>>` 这种较重的数据结构。
- 改为使用 edge 对应 face 使用次数的数组，判断 free/shared edge。
- `BuildFaceData()` 中减少重复查找和重复对象创建。
- 对点、单元、边数据构建做预分配和顺序写入。

效果：

```text
BaseIO::Perform::GetEdgeType cumulative: 约 88-192 ms
BaseIO::Perform::DefineDataId: 约 288-309 ms
```

这些阶段已经不是主要瓶颈。

### 8. 优化 FaceProperty 的点和单元构建

`FaceProperty::BuildPoints()` 和 `BuildElements()` 由多次 `push_back` 改为先 `resize`，再按索引写入。

同时：

- `TopLoc_Location` 的变换矩阵只取一次。
- 避免在每个点上重复构造不必要对象。

效果：

最新大模型日志：

```text
points=29.87 ms
elements=19.04 ms
```

这部分已经很轻。

### 9. 颜色提取缓存，避免每个 face 反复查 XCAF ColorTool

这是后期提升最明显的一步。

问题表现：

```text
BaseIO::BuildFaceData detail: color=22944.19 ms
```

也就是说，在 `BuildFaceData()` 中逐 face 调用颜色查询非常慢，尤其是大模型有 7 万多个 face 时，`ColorTool` 的查找成本会被放大。

优化后：

- 在收集 XCAF style 时，把 face 级颜色提前缓存到 `labelShapeColorMap`。
- 合并官方 style settings 时，也把 face 的 `ColorSurfRGBA` 缓存进去。
- `BuildFaceData()` 里优先从缓存读取颜色。
- 只有 shape/style 级别颜色才走较轻的 fallback。
- 移除了每个 face 上直接调用 `ColorTool::GetColor(face)` 的慢路径。

效果：

```text
优化前 color=22944.19 ms
优化后 color=11.58 ms
```

这一步把 `BuildModelTreeAndFaceData` 从几十秒压到了不到 1 秒：

```text
优化前 BuildModelTreeAndFaceData: 23710 ms
优化后 BuildModelTreeAndFaceData: 687 ms
```

这样做仍然保持颜色正确性的原因：

- 颜色不是随机生成时优先使用 STEP/XCAF 中读取到的 style。
- face 级颜色在前置收集阶段缓存，避免丢失。
- fallback color 只在 STEP 没有可用颜色时才使用。

### 10. 保持网格精度不变

本轮没有通过降低网格精度来换速度。

原因：

- 用户当前重点是正确读取模型层级、颜色、边线和拾取。
- 降低 deflection 或 angle 虽然能加速 `BRepMesh_IncrementalMesh`，但可能影响边线、曲面外观和拾取一致性。

当前网格化仍约 `12-13 s`，后续如果要继续优化，可以做“快速预览网格 + 精细网格”两档，而不是直接牺牲默认质量。

## 阶段耗时变化摘要

### 大模型 Test_CheLunBiZheng.stp

| 阶段 | 早期耗时 | 最新耗时 | 说明 |
| --- | ---: | ---: | --- |
| 总加载 | 259573 ms | 176946 ms | 总体减少约 31.8% |
| ReadFile | 约 27000 ms | 26927 ms | 基本由 OCCT 文件解析决定 |
| Transfer | 158272 ms 左右 | 131887 ms | 仍是最大瓶颈 |
| Mesh | 13191 ms 左右 | 12661 ms | 有波动，未牺牲精度 |
| BuildModelTreeAndFaceData | 48637 ms / 23710 ms | 687 ms | 颜色缓存后大幅下降 |
| BuildFaceData color | 22944.19 ms | 11.58 ms | 移除逐 face ColorTool 查询 |
| ModelTreeWidget::Populate | 多秒级 | 4-9 ms | Face 懒加载 |
| SceneGraph | JSON 链路 | 约 51 ms | 直接从模型树构建 |

### waizoulang.step

| 阶段 | 优化前后表现 |
| --- | --- |
| 总加载 | 从约 58251 ms 降到约 46134-50169 ms |
| ModelTreeWidget::Populate | 从约 2756 ms 降到约 13-14 ms |
| SceneGraph::PopulateFromModelTree | 约 42-43 ms |
| MeshBuffer::BuildUploadData | 约 37-40 ms |

## 为什么大模型不是按比例加速

大模型没有按 face 数量线性提速，主要原因是当前最大耗时不是应用层遍历，而是 OCCT 的 STEP 解析和 Transfer。

最新大模型总耗时约 `176946 ms`，其中：

```text
ReadFile + Transfer = 26927 + 131887 = 158814 ms
```

这已经占总时间约 `89.8%`。

也就是说，应用层就算再优化很多，最多也只能影响剩余约 10% 的时间。前面的优化已经把应用层明显压低了，所以后续收益会越来越集中在 OCCT Transfer、ReadFile 和 Mesh 上。

## 当前仍可继续优化的方向

### 1. 做可配置的 STEP fast reader mode

可以增加一个开关，用于测试：

```text
LayerMode=false
```

预期：

- 可能进一步降低 `Transfer`。
- 需要验证模型树层级、颜色、part 名称是否仍正确。

建议不要直接永久关闭，而是做成环境变量或设置项，方便 A/B 测试。

### 2. 快速预览网格 + 精细网格

当前 `Mesh` 约 `12-13 s`。可以考虑：

- 第一次显示使用较粗网格，先让模型出来。
- 后台再生成精细网格并替换。

这样能改善感知速度，但工程量比前面的优化更大，也要处理拾取和边线一致性。

### 3. 继续研究 OCCT Transfer 阶段

`Transfer` 是现在最大的瓶颈。可尝试方向：

- 对比不同 reader mode。
- 检查是否有不必要的 XCAF 数据被构造。
- 对比 Release 构建和 Debug 构建。
- 如果未来升级 OCCT，验证新版本 STEPCAF 导入性能。

### 4. Release 版本作为性能基准

性能测试应该优先使用 Release 构建。Debug 下 OCCT、Qt 容器、网格化和内存分配都会慢很多，不适合作为最终性能基准。

## 结论

本轮优化已经把主要应用层瓶颈基本处理完：

- 模型树 UI 从秒级降到毫秒级。
- JSON 中转被移出主链路。
- MeshDB 避免了大拷贝。
- BuildFaceData 中最慢的颜色查询从几十秒降到十几毫秒。
- 大模型总加载从约 259.6 秒降到约 176.9 秒。

下一阶段如果继续追求第一次加载速度，重点应该放在：

1. `STEPCAFControl_Reader::Transfer()` 的模式和数据范围。
2. `ReadFile()` 的文件解析成本。
3. `BRepMesh_IncrementalMesh` 的快速预览方案。

目前最值得优先验证的是可配置 fast reader mode，尤其是 `LayerMode=false` 对 Transfer 的影响，以及它是否会破坏颜色和层级读取。
