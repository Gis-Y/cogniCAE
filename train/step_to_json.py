#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STEP → JSON 转换器
==================
CADquery.cpp 的 Python 等价实现，使用相同的 OpenCascade 内核。
额外增加: 模型中心化到原点、可选的统一缩放。

用法:
  # 转换单个文件
  python step_to_json.py --input model.step --output model.json

  # 批量转换
  python step_to_json.py --input_dir ./steps --output_dir ./jsons

  # 中心化 + 缩放到指定包围盒
  python step_to_json.py --input_dir ./steps --output_dir ./jsons --center --scale_to 100

依赖:
  pip install cadquery  (会自动安装 OCP / OpenCascade)
"""

import json
import sys
import os
import glob
import math
import time
import argparse
from pathlib import Path
from typing import List, Dict, Tuple, Optional
import traceback
# ============================================================
# 导入 OCP (OpenCascade Python 绑定)
# cadquery 安装后自带
# ============================================================
try:
    import cadquery as cq
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_WIRE, TopAbs_REVERSED
    from OCP.TopoDS import TopoDS
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.GeomAbs import (
        GeomAbs_Line, GeomAbs_Circle, GeomAbs_Ellipse,
        GeomAbs_BSplineCurve, GeomAbs_BezierCurve,
        GeomAbs_Hyperbola, GeomAbs_Parabola, GeomAbs_OtherCurve,
    )
    from OCP.Geom import (
        Geom_Line, Geom_Circle, Geom_TrimmedCurve,
        Geom_BSplineCurve, Geom_BezierCurve, Geom_OffsetCurve,
    )
    from OCP.GeomLProp import GeomLProp_SLProps
    from OCP.GC import GC_MakeCircle
    from OCP.gp import gp_Pnt, gp_Vec
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    HAS_OCP = True
except ImportError:
    HAS_OCP = False
    print("错误: 未安装 cadquery / OCP")
    print("安装方式: pip install cadquery")
    print("  或: conda install -c conda-forge cadquery")


# ============================================================
# 辅助函数
# ============================================================

def _pnt_to_tuple(p: gp_Pnt) -> Tuple[float, float, float]:
    """gp_Pnt → (x, y, z) 元组"""
    return (p.X(), p.Y(), p.Z())


def _compute_face_normal(face) -> Optional[Tuple[float, float, float]]:
    """
    计算 TopoDS_Face 的外法线方向。
    在 UV 参数域中心点采样 surface normal，
    若 face orientation 为 REVERSED 则翻转。
    """
    try:
        # ✅ 用 Geom_Surface
        geom_surf = BRep_Tool.Surface_s(face)

        # 用 adaptor 只拿参数范围（这个没问题）
        surf = BRepAdaptor_Surface(face)

        u_min = surf.FirstUParameter()
        u_max = surf.LastUParameter()
        v_min = surf.FirstVParameter()
        v_max = surf.LastVParameter()

        u_mid = 0.5 * (u_min + u_max)
        v_mid = 0.5 * (v_min + v_max)

        props = GeomLProp_SLProps(geom_surf, u_mid, v_mid, 1, 1e-6)

        if not props.IsNormalDefined():
            return None

        normal = props.Normal()

        # ✅ 关键：处理方向
        if face.Orientation() == TopAbs_REVERSED:
            normal.Reverse()

        return (normal.X(), normal.Y(), normal.Z())
    except Exception as e:
        print("GeomLProp error:", e)
        traceback.print_exc()
        return None


def _round_recursive(obj, precision: int):
    """递归遍历数据结构，将所有 float 四舍五入到指定精度"""
    if isinstance(obj, float):
        return round(obj, precision)
    elif isinstance(obj, dict):
        return {k: _round_recursive(v, precision) for k, v in obj.items()}
    elif isinstance(obj, (list, tuple)):
        rounded = [_round_recursive(v, precision) for v in obj]
        return type(obj)(rounded) if isinstance(obj, tuple) else rounded
    else:
        return obj


def _pnt_distance(a: gp_Pnt, b: gp_Pnt) -> float:
    return a.Distance(b)


def _vec_magnitude(v: gp_Vec) -> float:
    return v.Magnitude()


# ============================================================
# 边类型判定 (对标 CADquery.cpp 中的 IsEdgeLine / TryGetEdgeAsArc)
# ============================================================

def _is_edge_line(edge, first: float, last: float, curve) -> bool:
    """
    判断一条边是否等价为直线
    对标 CADquery.cpp 的 IsEdgeLine():
      1. 底层曲线是 Geom_Line → 直接是直线
      2. BSpline/Bezier 但控制点共线 → 等价直线
      3. 采样判断直线性 → 兜底
    """
    if curve is None:
        return False

    # 解包 Trimmed / Offset
    base_curve = curve
    if isinstance(base_curve, Geom_TrimmedCurve):
        base_curve = base_curve.BasisCurve()
    if isinstance(base_curve, Geom_OffsetCurve):
        base_curve = base_curve.BasisCurve()

    # 情况 A: 底层是直线
    if isinstance(base_curve, Geom_Line):
        return True

    # 情况 B: BSpline/Bezier 控制点共线
    poles = None
    if isinstance(base_curve, Geom_BSplineCurve):
        n = base_curve.NbPoles()
        poles = [base_curve.Pole(i) for i in range(1, n + 1)]
    elif isinstance(base_curve, Geom_BezierCurve):
        n = base_curve.NbPoles()
        poles = [base_curve.Pole(i) for i in range(1, n + 1)]

    if poles and len(poles) >= 2:
        return _poles_are_collinear(poles)

    # 情况 C: 采样判断
    return _sample_is_line(curve, first, last)


def _poles_are_collinear(poles: list, tol: float = 1e-6) -> bool:
    """
    判断控制点是否共线
    对标 CADquery.cpp 的 polesAreCollinear lambda
    """
    # 找第一对不重合的点确定方向
    p0 = poles[0]
    dir_vec = None
    dir_len = 0.0

    for i in range(1, len(poles)):
        d = _pnt_distance(p0, poles[i])
        if d > tol:
            dir_vec = gp_Vec(p0, poles[i])
            dir_len = d
            break

    if dir_vec is None:
        return True  # 全部重合

    dir_vec.Divide(dir_len)

    # 检查每个点到直线的距离
    max_dev = 0.0
    scale = 0.0
    for p in poles:
        v = gp_Vec(p0, p)
        crossed = v.Crossed(dir_vec)
        dev = crossed.Magnitude()
        max_dev = max(max_dev, dev)
        scale = max(scale, v.Magnitude())

    scale = max(1.0, scale)
    return max_dev <= tol * scale


def _sample_is_line(curve, first: float, last: float,
                    n_samples: int = 10, tol: float = 1e-6) -> bool:
    """
    采样判断一条曲线是否近似直线
    对标 CADquery.cpp IsEdgeLine() 的兜底采样逻辑
    """
    p0 = curve.Value(first)
    p1 = curve.Value(last)
    dir_vec = gp_Vec(p0, p1)
    length = dir_vec.Magnitude()

    if length < 1e-7:
        return True

    dir_vec.Divide(length)

    max_dev = 0.0
    for i in range(1, n_samples):
        t = first + (last - first) * (i / n_samples)
        p = curve.Value(t)
        v = gp_Vec(p0, p)
        crossed = v.Crossed(dir_vec)
        max_dev = max(max_dev, crossed.Magnitude())

    return max_dev <= tol * max(1.0, length)


def _try_get_arc(curve, first: float, last: float) -> Optional[Tuple[gp_Pnt, gp_Pnt, gp_Pnt]]:
    """
    尝试将边识别为圆弧，返回 (起点, 中点, 终点)
    对标 CADquery.cpp 的 TryGetEdgeAsArc() + TryGetEdgeAsArc3D()
    """
    p_start = curve.Value(first)
    p_end = curve.Value(last)
    mid_param = 0.5 * (first + last)
    p_mid = curve.Value(mid_param)

    # 情况 A: 底层曲线本身就是圆
    base_curve = curve
    if isinstance(base_curve, Geom_TrimmedCurve):
        base_curve = base_curve.BasisCurve()

    if isinstance(base_curve, Geom_Circle):
        return (p_start, p_mid, p_end)

    # 情况 B: 三点拟合圆，校验误差
    try:
        mk = GC_MakeCircle(p_start, p_mid, p_end)
        if mk.IsDone():
            circ_geom = mk.Value()
            circ = circ_geom.Circ()
            r = circ.Radius()
            center = circ.Location()

            # 校验端点到圆心的距离
            tol = 1e-5
            r1 = _pnt_distance(p_start, center)
            r2 = _pnt_distance(p_mid, center)
            r3 = _pnt_distance(p_end, center)

            if (abs(r1 - r) < tol and abs(r2 - r) < tol and abs(r3 - r) < tol):
                # 额外检查: 夹角不能太小（避免把直线误判为大半径圆弧）
                v1 = gp_Vec(center, p_start)
                v2 = gp_Vec(center, p_end)
                if v1.Magnitude() > tol and v2.Magnitude() > tol:
                    cos_ang = v1.Dot(v2) / (v1.Magnitude() * v2.Magnitude())
                    cos_ang = max(-1.0, min(1.0, cos_ang))
                    ang = math.acos(cos_ang)
                    if ang >= math.radians(1.0):  # 至少1度
                        return (p_start, p_mid, p_end)
    except Exception:
        pass

    # 情况 C: 多点采样 + PCA 拟合圆 (对标 TryGetEdgeAsArc3D)
    try:
        import numpy as np
        n_samples = 25
        pts = []
        for i in range(n_samples):
            t = first + (last - first) * (i / (n_samples - 1))
            p = curve.Value(t)
            pts.append([p.X(), p.Y(), p.Z()])
        pts = np.array(pts)

        # PCA 求最佳平面
        centroid = pts.mean(axis=0)
        centered = pts - centroid
        cov = centered.T @ centered
        eigenvalues, eigenvectors = np.linalg.eigh(cov)

        normal = eigenvectors[:, 0]
        x_axis = eigenvectors[:, 2]
        y_axis = np.cross(normal, x_axis)
        y_norm = np.linalg.norm(y_axis)
        if y_norm < 1e-12:
            return None
        y_axis /= y_norm

        # 检查是否近似共面
        max_plane_err = max(abs(np.dot(p - centroid, normal)) for p in pts)
        scale = max(1e-6, math.sqrt(max(0.0, eigenvalues.max())))
        if max_plane_err > 1e-4 * scale:
            return None

        # 投影到2D做圆拟合
        pts_2d = np.array([[np.dot(p - centroid, x_axis), np.dot(p - centroid, y_axis)] for p in pts])
        n = len(pts_2d)
        A = np.column_stack([2 * pts_2d[:, 0], 2 * pts_2d[:, 1], np.ones(n)])
        b = pts_2d[:, 0]**2 + pts_2d[:, 1]**2
        x_sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
        cx, cy, c0 = x_sol
        radius = math.sqrt(max(0.0, c0 + cx**2 + cy**2))

        # 残差检验
        max_err = max(abs(math.sqrt((p[0]-cx)**2 + (p[1]-cy)**2) - radius) for p in pts_2d)
        if max_err > 1e-4:
            return None

        return (
            curve.Value(first),
            curve.Value(0.5 * (first + last)),
            curve.Value(last),
        )
    except Exception:
        return None


# ============================================================
# 单面边提取 (对标 CADquery.cpp::generateEdgesForFace)
# ============================================================

def extract_edges_for_face(face) -> List[Dict]:
    """
    从 TopoDS_Face 提取所有边，归类为 line 或 arc。

    ★ 朝向修复：
      OpenCASCADE 的 TopExp_Explorer 返回的子形状 orientation 是该子形状
      在其直接父级中的 orientation，并不自动向上传播。因此必须手动三层合成：
        should_flip = face.Orientation() × wire.Orientation() × edge.Orientation()
      （REVERSED × REVERSED = FORWARD，即 XOR 逻辑）
      这样 p1→p2 方向就与面法线右手定则一致，还原时 makeFromWires 才能
      重建出正确法线方向的面。
    """
    face_reversed = (face.Orientation() == TopAbs_REVERSED)
    edges_out = []

    # 第一层：遍历面的所有 Wire（外边界 FORWARD，内孔 REVERSED）
    wire_exp = TopExp_Explorer(face, TopAbs_WIRE)
    while wire_exp.More():
        wire = TopoDS.Wire_s(wire_exp.Current())
        wire_reversed = (wire.Orientation() == TopAbs_REVERSED)
        wire_exp.Next()

        # 第二层：遍历 Wire 中的所有 Edge
        edge_exp = TopExp_Explorer(wire, TopAbs_EDGE)
        while edge_exp.More():
            edge = TopoDS.Edge_s(edge_exp.Current())
            edge_reversed = (edge.Orientation() == TopAbs_REVERSED)
            edge_exp.Next()

            # 三层 XOR 合成：决定是否需要翻转 p1/p2
            should_flip = face_reversed ^ wire_reversed ^ edge_reversed

            try:
                adaptor = BRepAdaptor_Curve(edge)
            except Exception:
                continue

            first = adaptor.FirstParameter()
            last  = adaptor.LastParameter()
            ctype = adaptor.GetType()

            p1 = adaptor.Value(first)
            p2 = adaptor.Value(last)

            # 应用翻转（让 p1→p2 对应正确的边界遍历方向）
            if should_flip:
                p1, p2 = p2, p1

            # 跳过退化边（起终点重合），完整圆除外
            if p1.Distance(p2) < 1e-9 and ctype != GeomAbs_Circle:
                continue

            # ----- 判定: 直线 or 圆弧 -----
            if ctype == GeomAbs_Line:
                edges_out.append({
                    'type': 'line',
                    'p1': _pnt_to_tuple(p1),
                    'p2': _pnt_to_tuple(p2),
                })

            elif ctype == GeomAbs_Circle:
                mid_param = 0.5 * (first + last)
                pm = adaptor.Value(mid_param)

                edge_dict = {
                    'type': 'arc',
                    'p1': _pnt_to_tuple(p1),
                    'p2': _pnt_to_tuple(p2),
                    'pm': _pnt_to_tuple(pm),
                }

                # 提取圆弧参数（圆心、半径、轴向）
                try:
                    circ = adaptor.Circle()
                    edge_dict['center'] = _pnt_to_tuple(circ.Location())
                    edge_dict['radius'] = circ.Radius()
                    d = circ.Axis().Direction()
                    # ★ 圆弧 normal 方向也需要与面法线一致
                    #   若 p1/p2 翻转了，沿 arc 遍历方向反转，normal 也反向
                    if should_flip:
                        edge_dict['normal'] = (-d.X(), -d.Y(), -d.Z())
                    else:
                        edge_dict['normal'] = (d.X(), d.Y(), d.Z())
                except Exception:
                    try:
                        mk = GC_MakeCircle(p1, pm, p2)
                        if mk.IsDone():
                            circ = mk.Value().Circ()
                            edge_dict['center'] = _pnt_to_tuple(circ.Location())
                            edge_dict['radius'] = circ.Radius()
                            d = circ.Axis().Direction()
                            edge_dict['normal'] = (d.X(), d.Y(), d.Z())
                    except Exception:
                        pass

                edges_out.append(edge_dict)

            else:
                # BSpline / Bezier / Ellipse 等：尝试近似为直线或圆弧
                mid_param = 0.5 * (first + last)
                pm = adaptor.Value(mid_param)

                if _adaptor_is_line(adaptor, first, last):
                    edges_out.append({
                        'type': 'line',
                        'p1': _pnt_to_tuple(p1),
                        'p2': _pnt_to_tuple(p2),
                    })
                elif _adaptor_is_arc(adaptor, first, last):
                    edge_dict = {
                        'type': 'arc',
                        'p1': _pnt_to_tuple(p1),
                        'p2': _pnt_to_tuple(p2),
                        'pm': _pnt_to_tuple(pm),
                    }
                    try:
                        mk = GC_MakeCircle(p1, pm, p2)
                        if mk.IsDone():
                            circ = mk.Value().Circ()
                            edge_dict['center'] = _pnt_to_tuple(circ.Location())
                            edge_dict['radius'] = circ.Radius()
                            d = circ.Axis().Direction()
                            edge_dict['normal'] = (d.X(), d.Y(), d.Z())
                    except Exception:
                        pass
                    edges_out.append(edge_dict)
                else:
                    if p1.Distance(p2) > 1e-9:
                        edges_out.append({
                            'type': 'line',
                            'p1': _pnt_to_tuple(p1),
                            'p2': _pnt_to_tuple(p2),
                        })

    return edges_out


def _adaptor_is_line(adaptor, first: float, last: float,
                     n_samples: int = 10, tol: float = 1e-5) -> bool:
    """用 BRepAdaptor 采样判断曲线是否近似直线"""
    p0 = adaptor.Value(first)
    p1 = adaptor.Value(last)
    length = p0.Distance(p1)
    if length < 1e-9:
        return True

    dir_vec = gp_Vec(p0, p1)
    dir_vec.Divide(length)

    max_dev = 0.0
    for i in range(1, n_samples):
        t = first + (last - first) * (i / n_samples)
        p = adaptor.Value(t)
        v = gp_Vec(p0, p)
        dev = v.Crossed(dir_vec).Magnitude()
        max_dev = max(max_dev, dev)

    return max_dev <= tol * max(1.0, length)


def _adaptor_is_arc(adaptor, first: float, last: float,
                    n_samples: int = 15, tol: float = 1e-4) -> bool:
    """用 BRepAdaptor 采样判断曲线是否近似圆弧"""
    p_start = adaptor.Value(first)
    p_mid = adaptor.Value(0.5 * (first + last))
    p_end = adaptor.Value(last)

    try:
        mk = GC_MakeCircle(p_start, p_mid, p_end)
        if not mk.IsDone():
            return False
        circ = mk.Value().Circ()
        r = circ.Radius()
        center = circ.Location()

        # 检查所有采样点到圆心距离是否 ≈ r
        for i in range(n_samples):
            t = first + (last - first) * (i / (n_samples - 1))
            p = adaptor.Value(t)
            ri = p.Distance(center)
            if abs(ri - r) > tol * max(1.0, r):
                return False

        # 夹角不能太小
        v1 = gp_Vec(center, p_start)
        v2 = gp_Vec(center, p_end)
        if v1.Magnitude() > tol and v2.Magnitude() > tol:
            cos_ang = v1.Dot(v2) / (v1.Magnitude() * v2.Magnitude())
            ang = math.acos(max(-1.0, min(1.0, cos_ang)))
            if ang < math.radians(1.0):
                return False

        return True
    except Exception:
        return False


# ============================================================
# STEP 文件读取
# ============================================================

def read_step_shapes(filepath: str) -> list:
    """
    读取 STEP 文件，返回所有 TopoDS_Shape 列表
    对标 CADquery.cpp 的 ReadSTP() + GetShape()

    CADquery.cpp 使用 STEPCAFControl_Reader (XCAF) 来正确处理装配体。
    这里按优先级尝试三种方式:
      1. cadquery 高层导入 (最可靠，自动处理装配体/嵌套)
      2. XCAF 读取器 (对标 C++ 代码)
      3. 基础读取器 + 递归展开 (兜底)
    """
    filepath_str = str(filepath)
    shapes = []

    # ---- 方式 1: cadquery 高层导入 (最推荐) ----
    try:
        result = cq.importers.importStep(filepath_str)
        # importStep 返回 Workplane，提取底层 shape
        if hasattr(result, 'val'):
            top_shape = result.val()
            if hasattr(top_shape, 'wrapped'):
                shapes.append(top_shape.wrapped)
            else:
                shapes.append(top_shape)
        elif hasattr(result, 'wrapped'):
            shapes.append(result.wrapped)

        if shapes:
            # 验证能否找到面
            test_explorer = TopExp_Explorer(shapes[0], TopAbs_FACE)
            if test_explorer.More():
                return shapes
            # 找不到面，可能是 compound，尝试展开
            expanded = _expand_compound(shapes[0])
            if expanded:
                return expanded
    except Exception as e:
        print(f"  [cadquery导入] 失败: {e}，尝试 XCAF...")
        shapes = []

    # ---- 方式 2: XCAF 读取器 (对标 C++ 代码) ----
    try:
        from OCP.STEPCAFControl import STEPCAFControl_Reader
        from OCP.XCAFApp import XCAFApp_Application
        from OCP.XCAFDoc import XCAFDoc_DocumentTool
        from OCP.TDocStd import TDocStd_Document
        from OCP.TDF import TDF_LabelSequence
        from OCP.TCollection import TCollection_ExtendedString

        app = XCAFApp_Application.GetApplication_s()
        doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
        app.InitDocument(doc)

        reader = STEPCAFControl_Reader()
        reader.SetColorMode(True)
        reader.SetNameMode(True)

        status = reader.ReadFile(filepath_str)
        if status == IFSelect_RetDone:
            reader.Transfer(doc)
            shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
            labels = TDF_LabelSequence()
            shape_tool.GetFreeShapes(labels)

            for i in range(1, labels.Length() + 1):
                label = labels.Value(i)
                shape = shape_tool.GetShape_s(label)
                if shape is not None:
                    shapes.append(shape)

            if shapes:
                # 验证
                all_have_faces = False
                for s in shapes:
                    test = TopExp_Explorer(s, TopAbs_FACE)
                    if test.More():
                        all_have_faces = True
                        break
                if all_have_faces:
                    return shapes
                # 展开
                expanded = []
                for s in shapes:
                    expanded.extend(_expand_compound(s))
                if expanded:
                    return expanded

    except ImportError:
        print(f"  [XCAF] 不可用，尝试基础读取器...")
    except Exception as e:
        print(f"  [XCAF] 失败: {e}，尝试基础读取器...")
        shapes = []

    # ---- 方式 3: 基础读取器 + 递归展开 (兜底) ----
    reader = STEPControl_Reader()
    status = reader.ReadFile(filepath_str)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEP 读取失败: {filepath} (status={status})")

    reader.TransferRoots()

    # 尝试逐个 shape 提取
    n_shapes = reader.NbShapes()
    if n_shapes > 0:
        for i in range(1, n_shapes + 1):
            try:
                s = reader.Shape(i)
                shapes.append(s)
            except Exception:
                continue
    else:
        # 最后兜底
        try:
            shapes.append(reader.OneShape())
        except Exception:
            pass

    # 递归展开所有 compound
    expanded = []
    for s in shapes:
        exp = _expand_compound(s)
        expanded.extend(exp if exp else [s])

    return expanded if expanded else shapes


def _expand_compound(shape) -> list:
    """
    递归展开 Compound/CompSolid，直到找到包含 Face 的 shape
    """
    from OCP.TopAbs import TopAbs_COMPOUND, TopAbs_COMPSOLID, TopAbs_SOLID
    from OCP.TopoDS import TopoDS_Iterator

    # 先检查当前 shape 是否直接包含面
    face_explorer = TopExp_Explorer(shape, TopAbs_FACE)
    if face_explorer.More():
        return [shape]

    # 如果是 Compound/CompSolid，递归展开子项
    shape_type = shape.ShapeType()
    if shape_type in (TopAbs_COMPOUND, TopAbs_COMPSOLID):
        result = []
        it = TopoDS_Iterator(shape)
        while it.More():
            child = it.Value()
            result.extend(_expand_compound(child))
            it.Next()
        return result

    return []


def _transform_edges(edges: List[Dict], offset: Tuple, scale_factor: float) -> List[Dict]:
    """对边数据应用平移和缩放"""
    transformed = []
    for e in edges:
        te = dict(e)
        for key in ['p1', 'p2', 'pm', 'center']:
            if key in te and te[key] is not None:
                p = te[key]
                te[key] = (
                    (p[0] + offset[0]) * scale_factor,
                    (p[1] + offset[1]) * scale_factor,
                    (p[2] + offset[2]) * scale_factor,
                )
        if 'radius' in te and te['radius'] is not None:
            te['radius'] = te['radius'] * scale_factor
        transformed.append(te)
    return transformed


def get_bounding_box_from_shapes(shapes: list) -> Tuple[Tuple[float,float,float], Tuple[float,float,float]]:
    """计算多个 shape 的联合包围盒"""
    bbox = Bnd_Box()
    for shape in shapes:
        BRepBndLib.Add_s(shape, bbox)
    xmin, ymin, zmin, xmax, ymax, zmax = bbox.Get()
    return (xmin, ymin, zmin), (xmax, ymax, zmax)


# ============================================================
# 核心: STEP → JSON
# ============================================================

def step_to_json(filepath: str,
                 center: bool = True,
                 scale_to: float = None) -> Dict:
    """
    将 STEP 文件转换为 step_generate_batch.py 兼容的 JSON 格式

    Args:
        filepath:  STEP 文件路径
        center:    是否将模型中心化到原点
        scale_to:  如果指定，将模型缩放到此包围盒跨度 (mm)

    Returns:
        {
            "all_face_edges": [[{edge}, ...], ...],
            "metadata": {
                "source": "...",
                "bbox_original": {...},
                "center_offset": [...],
                "scale_factor": float,
            }
        }
    """
    # 1. 读取 STEP (支持装配体/嵌套)
    shapes = read_step_shapes(filepath)
    if not shapes:
        raise RuntimeError(f"STEP 文件为空或无法解析: {filepath}")

    # 2. 计算原始包围盒
    bb_min, bb_max = get_bounding_box_from_shapes(shapes)
    original_center = (
        0.5 * (bb_min[0] + bb_max[0]),
        0.5 * (bb_min[1] + bb_max[1]),
        0.5 * (bb_min[2] + bb_max[2]),
    )
    original_span = (
        bb_max[0] - bb_min[0],
        bb_max[1] - bb_min[1],
        bb_max[2] - bb_min[2],
    )
    max_span = max(original_span)

    # 3. 计算平移和缩放参数
    offset = (0.0, 0.0, 0.0)
    scale_factor = 1.0

    if center:
        offset = (-original_center[0], -original_center[1], -original_center[2])

    if scale_to is not None and max_span > 1e-12:
        scale_factor = scale_to / max_span

    # 4. 遍历所有面，提取边
    #    优先使用 cadquery 高层 API (诊断确认 result.faces().vals() 可用)
    #    兜底用 TopExp_Explorer
    all_face_edges = []
    face_normals = []
    face_count = 0

    # 方式 A: cadquery API (最可靠)
    try:
        cq_result = cq.importers.importStep(str(filepath))
        cq_faces = cq_result.faces().vals()

        for cq_face in cq_faces:
            # cq_face 是 cadquery.occ_impl.shapes.Face 对象
            topo_face = cq_face.wrapped if hasattr(cq_face, 'wrapped') else cq_face
            face_count += 1

            edges = extract_edges_for_face(topo_face)
            if not edges:
                continue

            # 计算面法线
            fn = _compute_face_normal(topo_face)

            # 应用平移和缩放
            if center or scale_to is not None:
                edges = _transform_edges(edges, offset, scale_factor)

            all_face_edges.append(edges)
            face_normals.append(list(fn) if fn else None)

    except Exception as e:
        print(f"  [cadquery面迭代] 失败 ({e})，改用 TopExp_Explorer...")

        # 方式 B: 低层 OCP API
        for shape in shapes:
            face_explorer = TopExp_Explorer(shape, TopAbs_FACE)
            while face_explorer.More():
                face = TopoDS.Face_s(face_explorer.Current())
                face_explorer.Next()
                face_count += 1

                edges = extract_edges_for_face(face)
                if not edges:
                    continue

                # 计算面法线
                fn = _compute_face_normal(face)

                if center or scale_to is not None:
                    edges = _transform_edges(edges, offset, scale_factor)

                all_face_edges.append(edges)
                face_normals.append(list(fn) if fn else None)

    if face_count == 0:
        print(f"  [警告] 遍历了 {len(shapes)} 个 shape，未找到任何 face")

    # 6. 构建结果
    result = {
        'all_face_edges': all_face_edges,
        'face_normals': face_normals,
        'metadata': {
            'source': os.path.basename(filepath),
            'bbox_original': {
                'min': list(bb_min),
                'max': list(bb_max),
                'span': list(original_span),
                'center': list(original_center),
            },
            'center_offset': list(offset),
            'scale_factor': scale_factor,
            'n_faces': len(all_face_edges),
            'n_edges': sum(len(f) for f in all_face_edges),
            'n_shapes_found': len(shapes),
            'n_faces_explored': face_count,
        }
    }

    return result


# ============================================================
# 批量处理（支持子文件夹，顺序编号输出）
# ============================================================

def find_step_files_recursive(input_dir: str) -> list[tuple[str, str]]:
    """
    递归查找所有 STEP 文件，保留子目录结构。

    返回: [(step_path, relative_subdir), ...]
    例:  步骤文件在 input_dir/A型材/part.step
         → ('/abs/path/A型材/part.step', 'A型材')
    根目录下的文件 subdir 为空字符串 ''
    """
    input_path = Path(input_dir)
    results = []
    for p in sorted(input_path.rglob('*')):
        if p.is_file() and p.suffix.lower() in {'.step', '.stp'}:
            rel = p.relative_to(input_path)
            subdir = str(rel.parent) if str(rel.parent) != '.' else ''
            results.append((str(p), subdir))
    return results


def batch_convert(input_dir: str, output_dir: str,
                  center: bool = True,
                  scale_to: float = None,
                  precision: int = 3):
    """
    批量将 STEP 文件转换为 JSON。

    - 递归遍历 input_dir 下所有子文件夹中的 STEP 文件
    - 在 output_dir 下按相同子文件夹结构输出
    - 输出文件命名: json_000001.json, json_000002.json ...
      （编号在子文件夹内独立从 1 开始）
    - 在每个子文件夹下生成 _name_map.json 记录原始文件名与编号的对应关系
    - 在 output_dir 根目录生成 _convert_stats.json 汇总统计
    """
    input_path  = Path(input_dir)
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)

    # 收集所有 STEP 文件，按子目录分组
    all_files = find_step_files_recursive(input_dir)
    if not all_files:
        print(f"在 {input_dir} 中未找到任何 STEP/STP 文件")
        return

    # 按 subdir 分组
    from collections import defaultdict as _dd
    by_subdir: dict[str, list[str]] = _dd(list)
    for step_path, subdir in all_files:
        by_subdir[subdir].append(step_path)

    total = len(all_files)
    print(f"找到 {total} 个 STEP 文件，分布在 {len(by_subdir)} 个子目录")
    print(f"中心化: {'是' if center else '否'}, 缩放: {scale_to if scale_to else '无'}")
    print("=" * 60)

    success, fail = 0, 0
    all_stats = []
    start_time = time.time()
    global_idx = 0  # 全局计数，用于进度显示

    for subdir in sorted(by_subdir.keys()):
        step_files = sorted(by_subdir[subdir])

        if not step_files:
            continue

        # 创建对应的输出子目录
        if subdir:
            sub_out = output_path / subdir
            label = subdir
        else:
            sub_out = output_path
            label = '(根目录)'
        sub_out.mkdir(parents=True, exist_ok=True)

        print(f"\n[{label}]  {len(step_files)} 个文件")
        print("-" * 60)

        # 该子目录下的名称映射表: {json_000001.json: original_stem}
        name_map = {}

        for local_idx, step_path in enumerate(step_files, start=1):
            global_idx += 1
            original_stem = Path(step_path).stem
            json_name = f"json_{local_idx:06d}.json"
            json_path = sub_out / json_name

            print(f"  ({global_idx}/{total}) {original_stem} → {json_name} ...",
                  end=" ", flush=True)

            try:
                result = step_to_json(step_path, center=center, scale_to=scale_to)
                result_rounded = _round_recursive(result, precision)

                # 在 JSON 中额外记录原始文件名，便于溯源
                result_rounded['metadata']['original_filename'] = original_stem

                with open(json_path, 'w', encoding='utf-8') as f:
                    json.dump(result_rounded, f, ensure_ascii=False, indent=None)

                meta = result['metadata']
                print(f"✓ {meta['n_faces']}面 {meta['n_edges']}边 "
                      f"跨度={[round(s,1) for s in meta['bbox_original']['span']]}")

                success += 1
                name_map[json_name] = original_stem
                all_stats.append({
                    'subdir':       subdir or '.',
                    'json_name':    json_name,
                    'original':     original_stem,
                    'n_faces':      meta['n_faces'],
                    'n_edges':      meta['n_edges'],
                    'max_span':     max(meta['bbox_original']['span']),
                    'bbox_span':    meta['bbox_original']['span'],
                })

            except Exception as e:
                print(f"✗ 错误: {e}")
                fail += 1
                name_map[json_name] = f"ERROR: {original_stem}"

        # 每个子目录写一个名称映射表
        map_path = sub_out / '_name_map.json'
        with open(map_path, 'w', encoding='utf-8') as f:
            json.dump(name_map, f, ensure_ascii=False, indent=2)

    # 汇总统计
    elapsed = time.time() - start_time
    print("\n" + "=" * 60)
    print(f"完成! 耗时: {elapsed:.1f}s  成功: {success}  失败: {fail}")

    if all_stats:
        spans = [s['max_span'] for s in all_stats]
        edges = [s['n_edges']  for s in all_stats]
        summary = {
            'total':    total,
            'success':  success,
            'fail':     fail,
            'center':   center,
            'scale_to': scale_to,
            'max_span': {
                'min':  min(spans), 'max': max(spans),
                'mean': round(sum(spans) / len(spans), 2),
            },
            'n_edges': {
                'min':  min(edges), 'max': max(edges),
                'mean': round(sum(edges) / len(edges), 2),
            },
            'details': all_stats,
        }
        stats_path = output_path / '_convert_stats.json'
        with open(stats_path, 'w', encoding='utf-8') as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print(f"统计信息 → {stats_path}")
        print(f"  包围盒跨度: {min(spans):.1f} ~ {max(spans):.1f} mm")
        print(f"  边数范围:   {min(edges)} ~ {max(edges)}")


# ============================================================
# 命令行入口
# ============================================================

if __name__ == '__main__':
    if not HAS_OCP:
        sys.exit(1)

    parser = argparse.ArgumentParser(
        description='STEP → JSON 转换器（支持子文件夹，顺序编号输出）')
    parser.add_argument('--input', type=str, default=None,
                        help='单文件模式: 输入 STEP 文件路径')
    parser.add_argument('--output', type=str, default=None,
                        help='单文件模式: 输出 JSON 文件路径')
    parser.add_argument('--input_dir', type=str, default=None,
                        help='批量模式: 输入根目录（递归处理子文件夹）')
    parser.add_argument('--output_dir', type=str, default=None,
                        help='批量模式: 输出根目录（保持子文件夹结构）')
    parser.add_argument('--no_center', action='store_true',
                        help='不做中心化（默认会中心化到原点）')
    parser.add_argument('--scale_to', type=float, default=None,
                        help='将模型最大跨度缩放到指定值 (mm)，不指定则不缩放')
    parser.add_argument('--precision', type=int, default=3,
                        help='JSON 浮点数小数位数（默认: 3）')

    args = parser.parse_args()
    do_center = not args.no_center

    if args.input:
        # 单文件模式
        output = args.output or str(Path(args.input).with_suffix('.json'))
        print(f"转换: {args.input}")
        print(f"中心化: {'是' if do_center else '否'}, 缩放: {args.scale_to or '无'}")

        result = step_to_json(args.input, center=do_center, scale_to=args.scale_to)
        meta = result['metadata']

        result_rounded = _round_recursive(result, args.precision)
        Path(output).parent.mkdir(parents=True, exist_ok=True)
        with open(output, 'w', encoding='utf-8') as f:
            json.dump(result_rounded, f, ensure_ascii=False)

        print(f"输出: {output}")
        print(f"面数: {meta['n_faces']}, 边数: {meta['n_edges']}")
        print(f"原始包围盒: {[round(s,1) for s in meta['bbox_original']['span']]}")

    elif args.input_dir:
        output_dir = args.output_dir or (args.input_dir.rstrip('/\\') + '_json')
        batch_convert(args.input_dir, output_dir,
                      center=do_center,
                      scale_to=args.scale_to,
                      precision=args.precision)

    else:
        parser.print_help()
        print("\n示例:")
        print("  # 单文件")
        print("  python step_to_json.py --input model.step --output model.json")
        print()
        print("  # 批量（递归子文件夹，按子目录编号输出）")
        print("  python step_to_json.py --input_dir ./steps --output_dir ./jsons")
        print()
        print("  # 不中心化")
        print("  python step_to_json.py --input_dir ./steps --output_dir ./jsons --no_center")