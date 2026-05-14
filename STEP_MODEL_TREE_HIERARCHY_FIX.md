# STEP 模型树层级与部件名称修复说明

## 问题现象

读取 `D:\stepdata\waizoulang.step` 后，模型树原来显示为：

```text
Model
└─ 外走廊
   └─ 司机室
      ├─ Face_...
      ├─ Face_...
      └─ ...
```

商业软件中对应结构是：

```text
外走廊
└─ 司机室
   ├─ QSJ69-71-11-101
   ├─ QSJ69-71-11-102
   └─ ...
```

也就是说，我们少读了一层 `QSJ69-...` 部件层级，并且把 Face 直接挂到了 `司机室` 下面。

## 根因

这份 STEP 文件里的 `QSJ69-...` 名称并不在常规 XCAF 装配组件标签上。

OCCT 的 `STEPCAFControl_Reader` 会把 STEP 装配结构读进 XCAF，但对于这份文件，`QSJ69-...` 名称实际藏在 STEP 原文的几何实体里，例如：

```step
#35423=MANIFOLD_SOLID_BREP('QSJ69-71-11-101',#100559);
#35424=MANIFOLD_SOLID_BREP('QSJ69-71-11-102',#100560);
#35425=MANIFOLD_SOLID_BREP('QSJ69-71-11-103',#100561);
```

并且这些 solid 不是全局随便排列的，它们通过 STEP representation 关系归属到对应部件：

```step
#22=SHAPE_REPRESENTATION_RELATIONSHIP('NONE','NONE',#55,#56);
#55=SHAPE_REPRESENTATION('\X2\53F8673A5BA4\X0\',(#32614),#32618);
#56=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#35423,#35424,#35425,...),#24);
```

其中 `#55` 解码后是 `司机室`，`#56` 是 `司机室` 对应的 BREP solid 列表。  
因此，仅靠 XCAF label name 读取不到 `QSJ69-...` 这一层。

## 修复思路

修复分成两条线：

1. 继续使用 OCCT/XCAF 读取正常装配层级，比如 `外走廊 -> 司机室`。
2. 对 STEP 原文做补充解析，恢复每个最低层部件下面的 solid 名称，比如 `司机室 -> QSJ69-71-11-101`。

这样既保留 OCCT 的几何、颜色、装配位置等能力，又能补回商软展示的零件名称层级。

## 具体做法

### 1. 读取 STEP 原文中的 solid 名称

在 [model/ModelIO/BaseIO.h](model/ModelIO/BaseIO.h) 中新增了 STEP 原文解析逻辑：

- 解析 `MANIFOLD_SOLID_BREP('name', ...)`，拿到 `QSJ69-...` 名称。
- 解析 `SHAPE_REPRESENTATION(name, ...)`，拿到部件名，例如 `司机室`。
- 解析 `ADVANCED_BREP_SHAPE_REPRESENTATION(... #solidIds ...)`，拿到该 representation 下的 solid 列表。
- 解析 `SHAPE_REPRESENTATION_RELATIONSHIP(... #rep, #advancedBrep)`，建立“部件名 -> solid 名称列表”的映射。

最终形成类似这样的关系：

```text
司机室 -> [QSJ69-71-11-101, QSJ69-71-11-102, QSJ69-71-11-103, ...]
```

### 2. 处理 STEP 字符串编码

STEP 文件里中文常写成类似：

```step
'\X2\53F8673A5BA4\X0\'
```

这不是普通 UTF-8 字符串，而是 STEP 的十六进制编码。  
所以新增了解码逻辑，把 `\X2\...\X0\` 和 `\X4\...\X0\` 转成 UTF-8 字符串。这样 `司机室`、`外走廊` 等中文名才能和 XCAF 读出来的节点名匹配。

### 3. 在最低层部件下补出 solid 节点

原逻辑中，最低层部件如果没有更细的 XCAF 子组件，就直接把 Face 挂到该部件下。

现在增加判断：

```text
如果当前最低层部件在 STEP 原文中有 solid 名称列表：
    跳过直接挂 Face 的流程
    按 solid 拆出 QSJ69-... 节点
    再把 Face 挂到对应 QSJ69-... 节点下
```

因此树会变成：

```text
外走廊
└─ 司机室
   ├─ QSJ69-71-11-101
   │  ├─ Face_...
   │  └─ Face_...
   ├─ QSJ69-71-11-102
   │  └─ Face_...
   └─ ...
```

### 4. 过滤 OCCT 内部自动名称

之前树里出现过这种名称：

```text
=>[0:1:1:100]
```

这是 OCCT/XCAF 的内部引用路径，不是用户可读部件名。  
已在 [scene/SceneGraph.cpp](scene/SceneGraph.cpp) 中过滤掉这类内部名，避免它们显示到模型树。

### 5. 避免 Face 名称覆盖模型树名称

[model/MeshDB.cpp](model/MeshDB.cpp) 中也做了保护：如果 Face 名称为空或是 `NoName`，不再用它覆盖树里已有的显示名。

## 为什么不能只靠 OCCT/XCAF

原因是 STEP 文件有多种写法：

- 有些软件会把零件名写到 PRODUCT / COMPONENT / XCAF label。
- 有些软件会把零件名写到 `MANIFOLD_SOLID_BREP`。
- 有些软件两边都写。

这份 `waizoulang.step` 属于第二种：  
`外走廊`、`司机室` 是 XCAF 可见的装配层级，但 `QSJ69-...` 是 BREP solid 实体名。如果只走 XCAF，就会缺失这一层。

## 验证方式

曾临时加过一个命令行导出入口，把 `waizoulang.step` 读成 JSON 树验证。验证结果中可以搜到：

```text
QSJ69-71-11-101
QSJ69-71-11-102
QSJ69-71-11-103
```

并且这些节点下面挂的是 Face。  
验证入口已撤掉，不影响正式程序。

最终编译命令：

```bat
cmd.exe /c 'call "D:\Program Files\Microsoft Visual Studio\2022\Community\Common7\Tools\VsDevCmd.bat" -arch=x64 && cmake --build out\build\debug --config Debug --target CogniCAE'
```

编译已通过。构建产物：

```text
D:\1_work\CogniCAEPro\out\build\debug\CogniCAE.exe
```

## 涉及文件

- [model/ModelIO/BaseIO.h](model/ModelIO/BaseIO.h)
  - 解析 STEP 原文中的 solid 名称。
  - 建立 representation 名称到 solid 名称列表的映射。
  - 在最低层部件下补出 `QSJ69-...` 节点。
  - 避免直接把 Face 挂到可拆分部件下。

- [model/ModelIO/ModelIO.h](model/ModelIO/ModelIO.h)
  - 读 STEP 成功后调用补充解析逻辑。
  - 每次读取新模型前清空旧的 STEP solid 名称缓存。

- [model/ModelIO/TreeLabel.h](model/ModelIO/TreeLabel.h)
  - 修复名称转 UTF-8 的内存处理。

- [model/MeshDB.cpp](model/MeshDB.cpp)
  - 避免 `NoName` 这类无效 Face 名称覆盖显示名。

- [scene/SceneGraph.cpp](scene/SceneGraph.cpp)
  - 过滤 `=>[0:1:...]` 这类 OCCT 内部名称。
  - 清理树重建时的分组缓存。

## 注意事项

这套方案保留了原来的 XCAF 读取作为主路径，STEP 原文解析只用于补充名字和树层级。  
如果后续遇到其他 CAD 软件导出的 STEP，且名称写在别的实体类型里，需要继续扩展 STEP 名称解析规则，而不是替换掉 OCCT 的读取流程。
