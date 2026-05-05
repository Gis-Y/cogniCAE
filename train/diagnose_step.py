#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STEP 文件诊断工具
诊断为什么提取不到面
"""
import sys

filepath = sys.argv[1] if len(sys.argv) > 1 else input("请输入 STEP 文件路径: ").strip()

import cadquery as cq
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import (
    TopAbs_COMPOUND, TopAbs_COMPSOLID, TopAbs_SOLID,
    TopAbs_SHELL, TopAbs_FACE, TopAbs_WIRE, TopAbs_EDGE, TopAbs_VERTEX,
)
from OCP.TopoDS import TopoDS, TopoDS_Iterator
from OCP.BRep import BRep_Tool
from OCP.STEPControl import STEPControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

TYPE_NAMES = {
    TopAbs_COMPOUND: "COMPOUND",
    TopAbs_COMPSOLID: "COMPSOLID",
    TopAbs_SOLID: "SOLID",
    TopAbs_SHELL: "SHELL",
    TopAbs_FACE: "FACE",
    TopAbs_WIRE: "WIRE",
    TopAbs_EDGE: "EDGE",
    TopAbs_VERTEX: "VERTEX",
}

def count_sub(shape, sub_type):
    """计算 shape 中某类型子元素的数量"""
    count = 0
    exp = TopExp_Explorer(shape, sub_type)
    while exp.More():
        count += 1
        exp.Next()
    return count

def print_tree(shape, indent=0):
    """递归打印 shape 树结构"""
    prefix = "  " * indent
    stype = shape.ShapeType()
    type_name = TYPE_NAMES.get(stype, f"UNKNOWN({stype})")

    # 统计子元素
    n_faces = count_sub(shape, TopAbs_FACE)
    n_edges = count_sub(shape, TopAbs_EDGE)

    print(f"{prefix}├─ {type_name}  (faces={n_faces}, edges={n_edges})")

    # 如果是容器类型，递归展开子项
    if stype in (TopAbs_COMPOUND, TopAbs_COMPSOLID):
        it = TopoDS_Iterator(shape)
        child_idx = 0
        while it.More():
            child = it.Value()
            if child_idx < 20:  # 最多打印20个子项
                print_tree(child, indent + 1)
            elif child_idx == 20:
                print(f"{prefix}  ... (更多子项省略)")
            child_idx += 1
            it.Next()
    elif stype == TopAbs_SOLID:
        it = TopoDS_Iterator(shape)
        while it.More():
            child = it.Value()
            print_tree(child, indent + 1)
            it.Next()
    elif stype == TopAbs_SHELL:
        n = count_sub(shape, TopAbs_FACE)
        print(f"{prefix}  └─ 包含 {n} 个 FACE")

print(f"\n{'='*60}")
print(f"诊断文件: {filepath}")
print(f"{'='*60}")

# ============ 方法 1: STEPControl_Reader ============
print(f"\n--- 方法1: STEPControl_Reader ---")
reader = STEPControl_Reader()
status = reader.ReadFile(str(filepath))
print(f"  ReadFile status: {status} (1=Done)")

if status == IFSelect_RetDone:
    reader.TransferRoots()
    n_shapes = reader.NbShapes()
    print(f"  NbShapes: {n_shapes}")

    shape = reader.OneShape()
    stype = shape.ShapeType()
    print(f"  OneShape 类型: {TYPE_NAMES.get(stype, stype)}")
    print(f"  OneShape IsNull: {shape.IsNull()}")

    # 包围盒
    bbox = Bnd_Box()
    BRepBndLib.Add_s(shape, bbox)
    xmin, ymin, zmin, xmax, ymax, zmax = bbox.Get()
    print(f"  包围盒: [{xmin:.1f},{ymin:.1f},{zmin:.1f}] ~ [{xmax:.1f},{ymax:.1f},{zmax:.1f}]")

    # 各类型子元素计数
    for sub_type, sub_name in TYPE_NAMES.items():
        n = count_sub(shape, sub_type)
        if n > 0:
            print(f"  {sub_name}: {n}")

    # 打印树结构
    print(f"\n  Shape 树结构:")
    print_tree(shape, indent=1)

    # 逐个 shape 检查
    if n_shapes > 1:
        print(f"\n  逐个 Shape 检查:")
        for i in range(1, min(n_shapes + 1, 6)):
            s = reader.Shape(i)
            st = s.ShapeType()
            nf = count_sub(s, TopAbs_FACE)
            ne = count_sub(s, TopAbs_EDGE)
            print(f"    Shape[{i}]: {TYPE_NAMES.get(st, st)}, faces={nf}, edges={ne}")

# ============ 方法 2: cadquery 导入 ============
print(f"\n--- 方法2: cadquery.importStep ---")
try:
    result = cq.importers.importStep(str(filepath))
    print(f"  返回类型: {type(result).__name__}")

    if hasattr(result, 'val'):
        val = result.val()
        print(f"  val() 类型: {type(val).__name__}")
        if hasattr(val, 'wrapped'):
            wrapped = val.wrapped
            stype = wrapped.ShapeType()
            print(f"  wrapped 类型: {TYPE_NAMES.get(stype, stype)}")
            nf = count_sub(wrapped, TopAbs_FACE)
            ne = count_sub(wrapped, TopAbs_EDGE)
            print(f"  faces={nf}, edges={ne}")

    # 尝试用 cadquery 自己的 API 获取面
    if hasattr(result, 'faces'):
        try:
            faces_wp = result.faces()
            face_list = faces_wp.vals()
            print(f"  result.faces().vals() 数量: {len(face_list)}")
        except Exception as e:
            print(f"  result.faces() 失败: {e}")

    if hasattr(result, 'solids'):
        try:
            solids_wp = result.solids()
            solid_list = solids_wp.vals()
            print(f"  result.solids().vals() 数量: {len(solid_list)}")
            for si, solid in enumerate(solid_list[:3]):
                if hasattr(solid, 'Faces'):
                    fs = solid.Faces()
                    print(f"    Solid[{si}].Faces() 数量: {len(fs)}")
        except Exception as e:
            print(f"  result.solids() 失败: {e}")

    if hasattr(result, 'shells'):
        try:
            shells_wp = result.shells()
            shell_list = shells_wp.vals()
            print(f"  result.shells().vals() 数量: {len(shell_list)}")
        except Exception as e:
            print(f"  result.shells() 失败: {e}")

    if hasattr(result, 'compounds'):
        try:
            comp_wp = result.compounds()
            comp_list = comp_wp.vals()
            print(f"  result.compounds().vals() 数量: {len(comp_list)}")
        except Exception as e:
            print(f"  result.compounds() 失败: {e}")

except Exception as e:
    print(f"  导入失败: {e}")

# ============ 方法 3: XCAF ============
print(f"\n--- 方法3: XCAF 读取器 ---")
try:
    from OCP.STEPCAFControl import STEPCAFControl_Reader as XReader
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.TDocStd import TDocStd_Document
    from OCP.TDF import TDF_LabelSequence
    from OCP.TCollection import TCollection_ExtendedString

    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    app.InitDocument(doc)

    xreader = XReader()
    xreader.SetColorMode(True)
    xreader.SetNameMode(True)

    xstatus = xreader.ReadFile(str(filepath))
    print(f"  ReadFile status: {xstatus}")

    if xstatus == IFSelect_RetDone:
        xreader.Transfer(doc)
        shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
        labels = TDF_LabelSequence()
        shape_tool.GetFreeShapes(labels)
        print(f"  FreeShapes 数量: {labels.Length()}")

        for i in range(1, min(labels.Length() + 1, 6)):
            label = labels.Value(i)
            shape = shape_tool.GetShape_s(label)
            if shape is not None:
                stype = shape.ShapeType()
                nf = count_sub(shape, TopAbs_FACE)
                ne = count_sub(shape, TopAbs_EDGE)
                print(f"    Label[{i}]: {TYPE_NAMES.get(stype, stype)}, faces={nf}, edges={ne}")
                if nf == 0:
                    print(f"      树结构:")
                    print_tree(shape, indent=3)
except ImportError as e:
    print(f"  XCAF 不可用: {e}")
except Exception as e:
    print(f"  XCAF 失败: {e}")

print(f"\n{'='*60}")
print("诊断完成。请将以上输出发给我，我来修复 step_to_json.py")
print(f"{'='*60}")
