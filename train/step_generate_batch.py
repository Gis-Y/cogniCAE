#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STEP文件批量生成器
扫描文件夹中的JSON边数据文件并生成STEP文件

用法: python step_generator.py <input_folder_path>
"""

import json
import sys
import os
from pathlib import Path
import time

try:
    import cadquery as cq
    from cadquery import Vector, Edge, Wire, Face
except ImportError as e:
    print(f"错误: 无法导入cadquery库: {e}")
    print("请确保已安装cadquery: pip install cadquery")
    sys.exit(1)


# ============================================================
# 全局容差配置
# q=14, COORD_RANGE=8000 → 量化步长 ≈ 0.977 单位
# ============================================================
SNAP_TOL  = 2.0   # 跨面端点对齐容差
PLANE_TOL = 2.0   # 面内共面投影容差
SEW_TOL   = 0.1   # 主 sewing 容差（snap 后残差小）
POSTCHECK_SPAN_TOL = 20.0  # Main candidate is kept below this bbox-span error.


# --- 辅助数学函数 ---

def _vec(t):
    return Vector(*t)

def _dist(a, b):
    ax, ay, az = a; bx, by, bz = b
    return ((ax-bx)**2+(ay-by)**2+(az-bz)**2)**0.5

def _is_collinear(a, b, c, tol=1e-7):
    ax,ay,az=a; bx,by,bz=b; cx,cy,cz=c
    ab=(bx-ax,by-ay,bz-az); ac=(cx-ax,cy-ay,cz-az)
    cxp=(ab[1]*ac[2]-ab[2]*ac[1], ab[2]*ac[0]-ab[0]*ac[2], ab[0]*ac[1]-ab[1]*ac[0])
    area=(cxp[0]**2+cxp[1]**2+cxp[2]**2)**0.5
    scale=_dist(a,b)+_dist(b,c)+_dist(a,c)
    return area<=tol*max(1.0,scale)

def _vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def _vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def _vnorm(a): return _dist(a,(0,0,0))
def _vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])


def _safe_make_line(p1, p2):
    if _dist(p1, p2) < 1e-6:
        return None
    try:
        return Edge.makeLine(_vec(p1), _vec(p2))
    except Exception:
        return None


def _stable_arc_midpoint(p1, pm, p2, center=None, radius=None):
    if center is None or radius is None or radius <= 1e-9:
        return pm
    try:
        v1 = _vsub(p1, center)
        v2 = _vsub(p2, center)
        l1 = _vnorm(v1)
        l2 = _vnorm(v2)
        if l1 <= 1e-9 or l2 <= 1e-9:
            return pm
        u1 = (v1[0]/l1, v1[1]/l1, v1[2]/l1)
        u2 = (v2[0]/l2, v2[1]/l2, v2[2]/l2)
        bis = (u1[0]+u2[0], u1[1]+u2[1], u1[2]+u2[2])
        bl = _vnorm(bis)
        if bl < 1e-9:
            bis = _vsub(pm, center)
            bl = _vnorm(bis)
        if bl < 1e-9:
            return pm
        minor = (
            center[0] + radius * bis[0] / bl,
            center[1] + radius * bis[1] / bl,
            center[2] + radius * bis[2] / bl,
        )
        major = (
            center[0] - radius * bis[0] / bl,
            center[1] - radius * bis[1] / bl,
            center[2] - radius * bis[2] / bl,
        )
        return minor if _dist(minor, pm) <= _dist(major, pm) else major
    except Exception:
        return pm


def _safe_make_arc(p1, pm, p2, center=None, normal=None, radius=None, use_center=False):
    if _dist(p1, p2) < 1e-9:
        return None
    if _is_collinear(p1, pm, p2):
        return _safe_make_line(p1, p2)

    if use_center and center is not None and radius is not None and radius > 1e-9:
        try:
            # Keep arc endpoints unchanged because they are shared BRep
            # vertices. Stabilize the bulge-defining midpoint from center and
            # endpoints instead of trusting the quantized midpoint directly.
            # The original midpoint is only used to choose the minor/major side.
            ppm = _stable_arc_midpoint(p1, pm, p2, center=center, radius=radius)
            if not _is_collinear(p1, ppm, p2):
                return Edge.makeThreePointArc(_vec(p1), _vec(ppm), _vec(p2))
        except Exception:
            pass

    try:
        return Edge.makeThreePointArc(_vec(p1), _vec(pm), _vec(p2))
    except Exception:
        return _safe_make_line(p1, p2)


def _append_safe_line(edges, p1, p2):
    edge = _safe_make_line(p1, p2)
    if edge is not None:
        edges.append(edge)


def _edge_points(edge_defs):
    pts = []
    for e in edge_defs:
        if 'p1' in e:
            pts.append(e['p1'])
        if 'p2' in e:
            pts.append(e['p2'])
        if e.get('type') == 'arc' and 'pm' in e:
            pts.append(e['pm'])
    return pts


def _bbox_from_points(points):
    if not points:
        return None
    return {
        'xmin': min(p[0] for p in points), 'xmax': max(p[0] for p in points),
        'ymin': min(p[1] for p in points), 'ymax': max(p[1] for p in points),
        'zmin': min(p[2] for p in points), 'zmax': max(p[2] for p in points),
    }


def _shape_bbox(shape):
    try:
        bb = shape.BoundingBox()
        return {
            'xmin': bb.xmin, 'xmax': bb.xmax,
            'ymin': bb.ymin, 'ymax': bb.ymax,
            'zmin': bb.zmin, 'zmax': bb.zmax,
        }
    except Exception:
        return None


def _shape_face_count(shape):
    try:
        return len(shape.Faces())
    except Exception:
        return None


def _bbox_span(bbox, axis):
    return max(0.0, bbox[f'{axis}max'] - bbox[f'{axis}min'])


def _bbox_violation_score(src, dst):
    if src is None or dst is None:
        return 0.0
    score = 0.0
    for axis in ('x', 'y', 'z'):
        span = _bbox_span(src, axis)
        margin = max(20.0, 0.25 * span)
        if dst[f'{axis}min'] < src[f'{axis}min'] - margin:
            score = max(score, src[f'{axis}min'] - margin - dst[f'{axis}min'])
        if dst[f'{axis}max'] > src[f'{axis}max'] + margin:
            score = max(score, dst[f'{axis}max'] - (src[f'{axis}max'] + margin))
        # Missing-span failures are as damaging as bbox explosions: a STEP file
        # can be valid yet contain only a small subset of the source faces.
        if dst[f'{axis}min'] > src[f'{axis}min'] + margin:
            score = max(score, dst[f'{axis}min'] - (src[f'{axis}min'] + margin))
        if dst[f'{axis}max'] < src[f'{axis}max'] - margin:
            score = max(score, src[f'{axis}max'] - margin - dst[f'{axis}max'])
    return score


def _bbox_span_error_score(src, dst):
    if src is None or dst is None:
        return float('inf')
    score = 0.0
    for axis in ('x', 'y', 'z'):
        score = max(score, abs(_bbox_span(dst, axis) - _bbox_span(src, axis)))
    return score


def _bbox_candidate_score(src, dst):
    """Score candidate readback by geometric bbox fidelity.

    The older postcheck only penalized bbox blow-up / severe shrinkage outside
    a tolerance band. That missed valid-but-truncated STEP files whose bbox span
    was still within the loose margin. For reranking, span fidelity is the more
    useful signal.
    """
    return max(_bbox_violation_score(src, dst), _bbox_span_error_score(src, dst))


def _bbox_reasonable(src, dst):
    return _bbox_violation_score(src, dst) <= 0.0


def _face_bbox_reasonable(face, edge_defs):
    """Reject OCC faces whose bbox explodes far outside source edge points."""
    src = _bbox_from_points(_edge_points(edge_defs))
    dst = _shape_bbox(face)
    return _bbox_reasonable(src, dst)


def _shape_bbox_reasonable_for_edges(shape, all_face_edges):
    edge_defs = [e for face_edges in all_face_edges for e in face_edges]
    return _face_bbox_reasonable(shape, edge_defs)


def _step_bbox_violation_score(step_path, all_face_edges):
    try:
        imported = cq.importers.importStep(str(step_path))
        shape = imported.val() if hasattr(imported, 'val') else imported
        src = _bbox_from_points(_edge_points([e for face_edges in all_face_edges for e in face_edges]))
        dst = _shape_bbox(shape)
        score = _bbox_candidate_score(src, dst)
        face_count = _shape_face_count(shape)
        expected_faces = len(all_face_edges)
        if face_count is not None and face_count < expected_faces:
            score += 10_000.0 * (expected_faces - face_count)
        try:
            if hasattr(shape, "isValid") and not shape.isValid():
                score += 1_000_000.0
        except Exception:
            pass
        try:
            free_edges = _count_free_edges(shape.wrapped if hasattr(shape, "wrapped") else shape)
            if free_edges > 0:
                score += 10_000.0 + free_edges
        except Exception:
            pass
        return score
    except Exception as e:
        print(f"  [postcheck] STEP readback failed: {e}")
        return float('inf')


def _step_bbox(step_path):
    try:
        imported = cq.importers.importStep(str(step_path))
        shape = imported.val() if hasattr(imported, 'val') else imported
        return _shape_bbox(shape)
    except Exception as e:
        print(f"  [postcheck] reference STEP readback failed: {e}")
        return None


def _step_bbox_violation_score_with_reference(step_path, all_face_edges, reference_bbox=None):
    if reference_bbox is None:
        return _step_bbox_violation_score(step_path, all_face_edges)
    try:
        imported = cq.importers.importStep(str(step_path))
        shape = imported.val() if hasattr(imported, 'val') else imported
        dst = _shape_bbox(shape)
        score = _bbox_candidate_score(reference_bbox, dst)
        face_count = _shape_face_count(shape)
        expected_faces = len(all_face_edges)
        if face_count is not None and face_count < expected_faces:
            score += 10_000.0 * (expected_faces - face_count)
        try:
            if hasattr(shape, "isValid") and not shape.isValid():
                score += 1_000_000.0
        except Exception:
            pass
        try:
            free_edges = _count_free_edges(shape.wrapped if hasattr(shape, "wrapped") else shape)
            if free_edges > 0:
                score += 10_000.0 + free_edges
        except Exception:
            pass
        return score
    except Exception as e:
        print(f"  [postcheck] STEP readback failed: {e}")
        return float('inf')


def _candidate_label_penalty(label):
    """Prefer true CAD arcs over faceted fallbacks when bbox scores are close."""
    if label == "linearized_arcs":
        return 1.0
    if label == "flat_faces_only":
        return 0.5
    return 0.0


def _export_best_step_candidate(candidates, output_file, all_face_edges, reference_bbox=None):
    """Export candidates, read them back, and keep the least bbox-violating STEP."""
    output_file = Path(output_file)
    best = None
    temp_paths = []
    for idx, (label, shape) in enumerate(candidates):
        if shape is None:
            continue
        tmp = output_file.with_name(f"{output_file.stem}__{label}.tmp.step")
        temp_paths.append(tmp)
        try:
            cq.exporters.export(shape, str(tmp))
            score = _step_bbox_violation_score_with_reference(tmp, all_face_edges, reference_bbox)
            adjusted_score = score + _candidate_label_penalty(label)
            print(f"  [postcheck] candidate={label}, bbox_violation={score:.6f}, adjusted={adjusted_score:.6f}")
            if best is None or adjusted_score < best[0]:
                best = (adjusted_score, score, label, tmp)
            if idx == 0 and label == "main" and score <= POSTCHECK_SPAN_TOL:
                os.replace(tmp, output_file)
                for other in temp_paths:
                    if other != tmp and other.exists():
                        try: other.unlink()
                        except Exception: pass
                print(f"  [postcheck] selected candidate={label} (within span tolerance)")
                return True
            if score <= 1e-6:
                os.replace(tmp, output_file)
                for other in temp_paths:
                    if other != tmp and other.exists():
                        try: other.unlink()
                        except Exception: pass
                print(f"  [postcheck] selected candidate={label}")
                return True
        except Exception as e:
            print(f"  [postcheck] candidate={label} export failed: {e}")

    if best is None:
        return False

    _adjusted_score, score, label, tmp = best
    os.replace(tmp, output_file)
    for other in temp_paths:
        if other != tmp and other.exists():
            try: other.unlink()
            except Exception: pass
    print(f"  [postcheck] selected best candidate={label}, bbox_violation={score:.6f}")
    return True


def _cluster_endpoints(edge_defs, tol=SNAP_TOL):
    """面内端点聚类"""
    reps = []
    def _find_rep(p):
        for r in reps:
            if _dist(p,r)<=tol: return r
        reps.append(p); return p
    new_defs = []
    for e in edge_defs:
        e2=dict(e)
        if e2['type'] in ('line','arc'):
            e2['p1']=_find_rep(e2['p1']); e2['p2']=_find_rep(e2['p2'])
        new_defs.append(e2)
    return new_defs


def _planarize_edges(edge_defs, tol=PLANE_TOL):
    """近似共面则投影到同一平面"""
    pts = [p for e in edge_defs for p in (e['p1'], e['p2'])]
    if len(pts)<3: return edge_defs
    p0=pts[0]
    def sv(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
    def cr(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
    def nm(a): return _dist(a,(0,0,0))
    def dt(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
    p1=max(pts,key=lambda q:_dist(q,p0))
    v01=sv(p1,p0)
    p2=max(pts,key=lambda q:nm(cr(v01,sv(q,p0))))
    n=cr(sv(p1,p0),sv(p2,p0)); nlen=nm(n)
    if nlen<1e-12: return edge_defs
    n=(n[0]/nlen,n[1]/nlen,n[2]/nlen)
    def ppd(q): v=sv(q,p0); return abs(dt(v,n))
    maxd=max(ppd(q) for q in pts)
    if maxd>50*tol: return edge_defs
    def proj(q):
        v=sv(q,p0); h=dt(v,n)
        return (q[0]-h*n[0],q[1]-h*n[1],q[2]-h*n[2])
    new_defs=[]
    for e in edge_defs:
        e2=dict(e); e2['p1']=proj(e['p1']); e2['p2']=proj(e['p2'])
        if e2['type']=='arc' and 'pm' in e2: e2['pm']=proj(e2['pm'])
        new_defs.append(e2)
    return new_defs


def _snap_global_endpoints(all_face_edges, tol=SNAP_TOL):
    """
    跨面全局端点对齐，两轮迭代保证传递性。
    A≈B, B≈C 时两轮后 A,B,C 都收敛到同一个代表点。
    """
    def _one_pass(data, tol):
        reps = []
        def find_rep(p):
            best_d, best_r = float('inf'), None
            for r in reps:
                d=_dist(p,r)
                if d<=tol and d<best_d: best_d,best_r=d,r
            if best_r is not None: return best_r
            reps.append(p); return p
        result=[]
        for face_edges in data:
            new_face=[]
            for e in face_edges:
                e2=dict(e)
                e2['p1']=find_rep(e['p1'])
                e2['p2']=find_rep(e['p2'])
                new_face.append(e2)
            result.append(new_face)
        return result

    all_face_edges=_one_pass(all_face_edges, tol)
    all_face_edges=_one_pass(all_face_edges, tol)
    return all_face_edges


def _linearize_edge_defs(edge_defs):
    new_defs = []
    for e in edge_defs:
        if e.get('type') == 'arc' and 'pm' in e:
            if _dist(e['p1'], e['pm']) >= 1e-6:
                new_defs.append({'type': 'line', 'p1': e['p1'], 'p2': e['pm']})
            if _dist(e['pm'], e['p2']) >= 1e-6:
                new_defs.append({'type': 'line', 'p1': e['pm'], 'p2': e['p2']})
        elif e.get('type') == 'line':
            if _dist(e['p1'], e['p2']) >= 1e-6:
                new_defs.append(dict(e))
    return new_defs


def _make_linearized_arc_compound(all_face_edges, face_normals=None):
    """Build a conservative faceted fallback by replacing arcs with two lines."""
    lin_faces = []
    for gi, edge_defs in enumerate(all_face_edges):
        expected_normal = face_normals[gi] if face_normals and gi < len(face_normals) else None
        line_defs = _linearize_edge_defs(edge_defs)
        if not line_defs:
            continue
        line_defs = _cluster_endpoints(line_defs, SNAP_TOL)
        line_defs = _planarize_edges(line_defs, PLANE_TOL)
        edges = []
        for e in line_defs:
            try:
                if _dist(e['p1'], e['p2']) >= 1e-6:
                    edges.append(Edge.makeLine(_vec(e['p1']), _vec(e['p2'])))
            except Exception:
                pass
        if not edges:
            continue
        try:
            wires = Wire.combine(edges, tol=SNAP_TOL)
            for wire in wires:
                try:
                    face = Face.makeFromWires(wire)
                    face = _fix_face_normal(face, expected_normal)
                    lin_faces.append(face)
                except Exception:
                    pass
        except Exception:
            pass
    if not lin_faces:
        return None
    return cq.Compound.makeCompound(lin_faces)


def _make_center_arc_compound(all_face_edges, face_normals=None):
    """Build a fallback whose arc edges prefer stored center/normal/radius data."""
    arc_faces = []

    def build_faces(edge_defs, expected_normal, use_center):
        edges = []
        for e in edge_defs:
            if e.get('type') == 'line':
                _append_safe_line(edges, e['p1'], e['p2'])
            elif e.get('type') == 'arc' and 'pm' in e:
                arc = _safe_make_arc(
                    e['p1'], e['pm'], e['p2'],
                    e.get('center'), e.get('normal'), e.get('radius'),
                    use_center=use_center,
                )
                if arc is not None:
                    edges.append(arc)
                else:
                    _append_safe_line(edges, e['p1'], e['p2'])
        if not edges:
            return []
        faces = []
        try:
            wires = Wire.combine(edges, tol=SNAP_TOL)
            for wire in wires:
                try:
                    face = Face.makeFromWires(wire)
                    face = _fix_face_normal(face, expected_normal)
                    faces.append(face)
                except Exception:
                    pass
        except Exception:
            pass
        return faces

    for gi, edge_defs in enumerate(all_face_edges):
        expected_normal = face_normals[gi] if face_normals and gi < len(face_normals) else None
        edge_defs = _cluster_endpoints(edge_defs, SNAP_TOL)
        edge_defs = _planarize_edges(edge_defs, PLANE_TOL)
        faces = build_faces(edge_defs, expected_normal, use_center=True)
        if not faces:
            faces = build_faces(edge_defs, expected_normal, use_center=False)
        arc_faces.extend(faces)
    if not arc_faces:
        return None
    return cq.Compound.makeCompound(arc_faces)


def _count_free_edges(shape):
    """统计 shape 中的自由边数量，返回 -1 表示统计失败"""
    try:
        from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_EDGE
        fb=ShapeAnalysis_FreeBounds(shape, SEW_TOL*10)
        exp=TopExp_Explorer(fb.GetOpenWires(), TopAbs_EDGE)
        count=0
        while exp.More(): count+=1; exp.Next()
        return count
    except Exception:
        return -1


def _diagnose_free_edges(shape, label=""):
    """打印自由边端点坐标，帮助分析偏差来源"""
    try:
        from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_EDGE
        from OCP.TopoDS import TopoDS
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        fb=ShapeAnalysis_FreeBounds(shape, SEW_TOL*10)
        exp=TopExp_Explorer(fb.GetOpenWires(), TopAbs_EDGE)
        free_edges=[]
        while exp.More():
            edge=TopoDS.Edge_s(exp.Current()); exp.Next()
            try:
                adaptor=BRepAdaptor_Curve(edge)
                p1=adaptor.Value(adaptor.FirstParameter())
                p2=adaptor.Value(adaptor.LastParameter())
                free_edges.append(((p1.X(),p1.Y(),p1.Z()),(p2.X(),p2.Y(),p2.Z())))
            except Exception:
                pass
        if free_edges:
            print(f"  [自由边{label}] 共 {len(free_edges)} 条:")
            for i,(a,b) in enumerate(free_edges[:5]):
                print(f"    #{i}: ({a[0]:.2f},{a[1]:.2f},{a[2]:.2f})→({b[0]:.2f},{b[1]:.2f},{b[2]:.2f})")
            if len(free_edges)>5:
                print(f"    ...还有 {len(free_edges)-5} 条")
        else:
            print(f"  [自由边{label}] 无自由边 ✓")
        return len(free_edges)
    except Exception as e:
        print(f"  [自由边诊断失败] {e}"); return -1


def _shapefix(shape, tol=SEW_TOL):
    """用 OCC ShapeFix_Shape 修复 sewing 遗留的拓扑问题"""
    try:
        from OCP.ShapeFix import ShapeFix_Shape
        fixer=ShapeFix_Shape(shape)
        fixer.SetPrecision(tol)
        fixer.SetMinTolerance(tol*0.1)
        fixer.SetMaxTolerance(tol*20)
        fixer.Perform()
        fixed=fixer.Shape()
        return fixed
    except Exception as e:
        print(f"  [ShapeFix 失败] {e}"); return shape


def _iterative_sewing(all_faces, base_tol=SEW_TOL):
    """
    迭代式 sewing：先用小容差，如果还有自由边则逐步放大。
    每轮都选自由边最少的结果，避免大容差一次性把面吃掉。
    """
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Sewing

    best_sewed=None; best_count=float('inf')

    for tol in [base_tol, base_tol*10, base_tol*50]:
        sewer=BRepBuilderAPI_Sewing(tol)
        for f in all_faces: sewer.Add(f.wrapped)
        sewer.Perform()
        sewed=sewer.SewedShape()
        count=_count_free_edges(sewed)
        print(f"  sewing(tol={tol:.3f}): 自由边={count}")
        if count<best_count:
            best_count=count; best_sewed=sewed
        if count==0: break

    return best_sewed


def _get_face_normal_at_center(face_wrapped):
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.gp import gp_Pnt as _P, gp_Vec as _V
        from OCP.TopAbs import TopAbs_REVERSED
        surf=BRepAdaptor_Surface(face_wrapped)
        u_mid=0.5*(surf.FirstUParameter()+surf.LastUParameter())
        v_mid=0.5*(surf.FirstVParameter()+surf.LastVParameter())
        pnt=_P(); d1u=_V(); d1v=_V()
        surf.D1(u_mid,v_mid,pnt,d1u,d1v)
        nv=d1u.Crossed(d1v); mag=nv.Magnitude()
        if mag<1e-12: return None
        nv.Divide(mag)
        if face_wrapped.Orientation()==TopAbs_REVERSED: nv.Reverse()
        return (nv.X(),nv.Y(),nv.Z())
    except Exception:
        return None


def _reverse_face(face):
    from OCP.TopoDS import TopoDS
    return cq.Face(TopoDS.Face_s(face.wrapped.Reversed()))


def _fix_face_normal(face, expected_normal):
    if expected_normal is None: return face
    ex,ey,ez=expected_normal
    if (ex**2+ey**2+ez**2)**0.5<1e-12: return face
    actual=_get_face_normal_at_center(face.wrapped)
    if actual is not None:
        if actual[0]*ex+actual[1]*ey+actual[2]*ez<0: return _reverse_face(face)
        return face
    try:
        center=face.Center(); n=face.normalAt(center)
        if n.x*ex+n.y*ey+n.z*ez<0: return _reverse_face(face)
    except Exception:
        pass
    return face


def _post_sewing_fix_normals(sewed_shape, original_faces, face_normals_map):
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopoDS import TopoDS
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Sewing

    if not face_normals_map: return sewed_shape
    ref_points=[]
    for idx,fn in face_normals_map.items():
        if fn is None or idx>=len(original_faces): continue
        try:
            c=original_faces[idx].Center()
            ref_points.append(((c.x,c.y,c.z),fn))
        except Exception:
            pass
    if not ref_points: return sewed_shape

    fixed_faces=[]; any_flipped=False
    exp=TopExp_Explorer(sewed_shape,TopAbs_FACE)
    while exp.More():
        topo_face=TopoDS.Face_s(exp.Current()); exp.Next()
        try:
            cq_face=cq.Face(topo_face); fc=cq_face.Center()
            fc_t=(fc.x,fc.y,fc.z)
            best_dist=float('inf'); best_normal=None
            for ref_c,ref_n in ref_points:
                d=_dist(fc_t,ref_c)
                if d<best_dist: best_dist=d; best_normal=ref_n
            if best_normal is not None:
                actual=_get_face_normal_at_center(topo_face)
                if actual is not None:
                    ex,ey,ez=best_normal
                    if actual[0]*ex+actual[1]*ey+actual[2]*ez<0:
                        topo_face=TopoDS.Face_s(topo_face.Reversed()); any_flipped=True
        except Exception:
            pass
        fixed_faces.append(cq.Face(topo_face))

    if not any_flipped: return sewed_shape
    try:
        sewer=BRepBuilderAPI_Sewing(SEW_TOL)
        sewer.SetNonManifoldMode(True)
        for f in fixed_faces: sewer.Add(f.wrapped)
        sewer.Perform()
        return sewer.SewedShape()
    except Exception:
        try: return cq.Compound.makeCompound(fixed_faces).wrapped
        except Exception: return sewed_shape


# --- 核心逻辑 ---

def load_edges_from_json(json_file):
    try:
        with open(json_file,'r',encoding='utf-8') as f: data=json.load(f)
        print(f"  读取JSON成功")
        return data.get('all_face_edges',[]), data.get('face_normals',[])
    except Exception as e:
        print(f"    [读取错误] {e}"); return None, None


def generate_step_from_edges(all_face_edges, output_file, face_normals=None, reference_step=None):
    reference_bbox = _step_bbox(reference_step) if reference_step else None
    if reference_bbox is not None:
        print(f"  [postcheck] using reference STEP bbox: {reference_step}")
    """从边数据生成STEP文件"""

    # ===== 第一步：跨面全局端点对齐（两轮迭代） =====
    all_face_edges=_snap_global_endpoints(all_face_edges, tol=SNAP_TOL)

    # ===== 第二步：构建曲面（圆弧→直纹面） =====
    cyl_faces=[]; cyl_expected_n=[]
    built_arc_group=[False]*len(all_face_edges)

    print(face_normals)
    for gi, edge_defs in enumerate(all_face_edges):
        print(f"  处理第 {gi} 个面，边数: {len(edge_defs)}")
        arcs=[e for e in edge_defs if e['type']=='arc']
        arc_objs=[]
        for e in arcs:
            p1,pm,p2=e['p1'],e['pm'],e['p2']
            try:
                stored_normal=e.get('normal',None); stored_center=e.get('center',None); stored_radius=e.get('radius',None)
                edge_obj=_safe_make_arc(p1,pm,p2,stored_center,stored_normal,stored_radius)
                if edge_obj is None:
                    continue
                if stored_normal is None or stored_center is None:
                    v1=(pm[0]-p1[0],pm[1]-p1[1],pm[2]-p1[2]); v2=(p2[0]-pm[0],p2[1]-pm[1],p2[2]-pm[2])
                    cx=v1[1]*v2[2]-v1[2]*v2[1]; cy=v1[2]*v2[0]-v1[0]*v2[2]; cz=v1[0]*v2[1]-v1[1]*v2[0]
                    nlen=(cx**2+cy**2+cz**2)**0.5
                    computed_normal=(cx/nlen,cy/nlen,cz/nlen) if nlen>1e-10 else stored_normal
                    if stored_center is None:
                        try:
                            from OCP.GC import GC_MakeCircle
                            from OCP.gp import gp_Pnt
                            mk=GC_MakeCircle(gp_Pnt(*p1),gp_Pnt(*pm),gp_Pnt(*p2))
                            if mk.IsDone():
                                circ=mk.Value().Circ(); loc=circ.Location()
                                computed_center=(loc.X(),loc.Y(),loc.Z()); computed_radius=circ.Radius()
                                d=circ.Axis().Direction(); computed_normal=(d.X(),d.Y(),d.Z())
                            else: computed_center=None; computed_radius=stored_radius
                        except Exception: computed_center=None; computed_radius=stored_radius
                    else: computed_center=stored_center; computed_radius=stored_radius
                else: computed_normal=stored_normal; computed_center=stored_center; computed_radius=stored_radius
                arc_objs.append({'edge':edge_obj,'p1':p1,'pm':pm,'p2':p2,
                                 'center':computed_center,'normal':computed_normal,'radius':computed_radius})
            except Exception: continue

        for i in range(len(arc_objs)):
            for j in range(i+1,len(arc_objs)):
                a1,a2=arc_objs[i],arc_objs[j]
                n1,n2=a1['normal'],a2['normal']
                if not n1 or not n2: continue
                if _vnorm(n1)<1e-12 or _vnorm(n2)<1e-12: continue
                n1u=(n1[0]/_vnorm(n1),n1[1]/_vnorm(n1),n1[2]/_vnorm(n1))
                n2u=(n2[0]/_vnorm(n2),n2[1]/_vnorm(n2),n2[2]/_vnorm(n2))
                if abs(_vdot(n1u,n2u))<1-1e-3: continue
                dc=_vsub(a2['center'],a1['center']) if a1['center'] and a2['center'] else (0,0,0)
                if _vnorm(dc)>0 and _vnorm(_vcross(dc,n1u))>1e-3*max(1.0,_vnorm(dc)): continue
                same=_dist(a1['p1'],a2['p1'])+_dist(a1['p2'],a2['p2'])
                oppo=_dist(a1['p1'],a2['p2'])+_dist(a1['p2'],a2['p1'])
                e2=a2['edge']
                if oppo<same:
                    e2=_safe_make_arc(a2['p2'],a2['pm'],a2['p1'],a2.get('center'),a2.get('normal'),a2.get('radius'))
                    if e2 is None:
                        e2=_safe_make_line(a2['p2'],a2['p1'])
                    if e2 is None:
                        continue
                try:
                    rf=Face.makeRuledSurface(a1['edge'],e2)
                    expected_normal=face_normals[gi] if face_normals and gi<len(face_normals) else None
                    rf=_fix_face_normal(rf,expected_normal)
                    if not _face_bbox_reasonable(rf, edge_defs):
                        print(f"    [skip] ruled surface bbox exceeds source edges on face {gi}")
                        continue
                    cyl_faces.append(rf); cyl_expected_n.append(expected_normal); built_arc_group[gi]=True
                except Exception: continue

    # ===== 第三步：构建平面面片 =====
    faces=[]; faces_expected_n=[]
    for gi, edge_defs in enumerate(all_face_edges):
        expected_normal=face_normals[gi] if face_normals and gi<len(face_normals) else None
        has_arc=any(e.get('type')=='arc' for e in edge_defs)
        if not has_arc:
            edge_defs=_cluster_endpoints(edge_defs, SNAP_TOL)
            edge_defs=_planarize_edges(edge_defs, PLANE_TOL)
            edges=[]
            for e in edge_defs:
                if e['type']=='line':
                    _append_safe_line(edges, e['p1'], e['p2'])
                elif e['type']=='arc':
                    p1,pm,p2=e['p1'],e['pm'],e['p2']
                    arc=_safe_make_arc(p1,pm,p2,e.get('center'),e.get('normal'),e.get('radius'))
                    if arc is not None:
                        edges.append(arc)
                    else:
                        _append_safe_line(edges, p1, pm)
                        _append_safe_line(edges, pm, p2)
            if not edges: continue
            try:
                wires=Wire.combine(edges, tol=SNAP_TOL)
                if len(wires)==0: continue
                for wire in wires:
                    try:
                        face=Face.makeFromWires(wire)
                        face=_fix_face_normal(face,expected_normal)
                        faces.append(face); faces_expected_n.append(expected_normal)
                    except Exception: continue
            except Exception: continue
        else:
            if gi<len(built_arc_group) and built_arc_group[gi]: continue
            edges=[]
            for e in edge_defs:
                if e.get('type')=='line':
                    if _dist(e['p1'], e['p2']) < 1e-6:
                        continue
                    try:
                        edges.append(Edge.makeLine(_vec(e['p1']),_vec(e['p2'])))
                    except Exception:
                        continue
                elif e.get('type')=='arc':
                    p1,pm,p2=e['p1'],e['pm'],e['p2']
                    arc=_safe_make_arc(p1,pm,p2,e.get('center'),e.get('normal'),e.get('radius'))
                    if arc is not None:
                        edges.append(arc)
                    else:
                        _append_safe_line(edges, p1, p2)
            try:
                wires=Wire.combine(edges, tol=SNAP_TOL)
                if len(wires)>0:
                    face=Face.makeFromWires(wires[0])
                    face=_fix_face_normal(face,expected_normal)
                    faces.append(face); faces_expected_n.append(expected_normal); continue
            except Exception: pass
            try:
                from OCP.BRepFill import BRepFill_Filling
                from OCP.GeomAbs import GeomAbs_C0
                filler=BRepFill_Filling()
                for ed in edges: filler.Add(ed.wrapped,GeomAbs_C0)
                filler.Build()
                try: face=cq.Face(filler.Face())
                except Exception: face=cq.Shape(filler.Shape()).Faces()[0]
                face=_fix_face_normal(face,expected_normal)
                faces.append(face); faces_expected_n.append(expected_normal)
            except Exception: pass

    # ===== 第四步：迭代缝合 + ShapeFix =====
    all_faces=faces+cyl_faces
    all_expected_normals=faces_expected_n+cyl_expected_n
    print(f"  构建面: 平面 {len(faces)}, 曲面 {len(cyl_faces)}, 合计 {len(all_faces)}")

    if len(all_faces)==0:
        print('    [跳过] 没有有效面片'); return False

    face_normals_map={i:en for i,en in enumerate(all_expected_normals) if en is not None}

    def _shape_to_result(sewed_topo):
        """
        从 sewing 结果中鲁棒地提取 Solid/Compound。
        处理 sewing 返回 Shell / Compound of Shells / Compound of Faces 等各种情况。
        """
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_SOLID, TopAbs_SHELL, TopAbs_FACE
        from OCP.TopoDS import TopoDS
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
        from OCP.ShapeFix import ShapeFix_Solid

        shape = cq.Shape(sewed_topo)

        # 1. 优先取 Solid
        solids = shape.Solids()
        if len(solids) == 1:
            print(f"  → 提取到 1 个 Solid")
            return solids[0]
        if len(solids) > 1:
            print(f"  → 提取到 {len(solids)} 个 Solid，合并为 Compound")
            return cq.Compound.makeCompound(solids)

        # 2. 尝试从 Shell 构建 Solid
        shells = shape.Shells()
        print(f"  → 未找到 Solid，找到 {len(shells)} 个 Shell，尝试构建 Solid")
        built_solids = []
        for shell in shells:
            try:
                # 用 ShapeFix_Solid 修复 Shell 并转为 Solid
                fixer = ShapeFix_Solid()
                solid_topo = fixer.SolidFromShell(shell.wrapped)
                if solid_topo is not None:
                    built_solids.append(cq.Solid(solid_topo))
                    continue
            except Exception:
                pass
            try:
                # 直接用 BRepBuilderAPI_MakeSolid
                mk = BRepBuilderAPI_MakeSolid(shell.wrapped)
                if mk.IsDone():
                    built_solids.append(cq.Solid(mk.Solid()))
            except Exception:
                pass

        if len(built_solids) == 1:
            print(f"  → Shell→Solid 成功")
            return built_solids[0]
        if len(built_solids) > 1:
            print(f"  → Shell→Solid 成功，合并 {len(built_solids)} 个")
            return cq.Compound.makeCompound(built_solids)

        # 3. 直接从原始面列表强行构建 Shell→Solid
        print(f"  → 尝试直接从 {len(all_faces)} 个面构建 Shell→Solid")
        try:
            from OCP.BRep import BRep_Builder
            from OCP.TopoDS import TopoDS_Shell, TopoDS_Compound
            builder = BRep_Builder()
            occ_shell = TopoDS_Shell()
            builder.MakeShell(occ_shell)
            for f in all_faces:
                builder.Add(occ_shell, f.wrapped)
            fixer = ShapeFix_Solid()
            solid_topo = fixer.SolidFromShell(occ_shell)
            if solid_topo is not None:
                print(f"  → 强制 Shell→Solid 成功")
                return cq.Solid(solid_topo)
        except Exception as e:
            print(f"  → 强制 Shell→Solid 失败: {e}")

        # 4. 最终兜底：Compound of Faces（保证文件能导出，几何可见）
        print(f"  → 兜底: 导出 Compound of Faces")
        return cq.Compound.makeCompound(all_faces)

    result = None
    try:
        # ★ 迭代式 sewing，自动选自由边最少的容差轮次
        sewed = _iterative_sewing(all_faces, base_tol=SEW_TOL)

        # ★ ShapeFix 修复残留拓扑问题
        sewed = _shapefix(sewed, tol=SEW_TOL)

        # 诊断打印
        _diagnose_free_edges(sewed, " (sewing+fix后)")

        # 法线修正
        if face_normals_map:
            sewed = _post_sewing_fix_normals(sewed, all_faces, face_normals_map)

        # ★ 鲁棒结果提取
        result = _shape_to_result(sewed)

    except Exception as ex:
        print(f"  [缝合异常] {ex}")
        result = _shape_to_result(None) if False else cq.Compound.makeCompound(all_faces)

    if result is not None:
        try:
            candidates = [
                ("main", result),
                ("face_compound", cq.Compound.makeCompound(all_faces)),
                ("flat_faces_only", cq.Compound.makeCompound(faces) if faces else None),
                ("center_arcs", _make_center_arc_compound(all_face_edges, face_normals)),
                ("linearized_arcs", _make_linearized_arc_compound(all_face_edges, face_normals)),
            ]
            if not _export_best_step_candidate(candidates, output_file, all_face_edges, reference_bbox=reference_bbox):
                return False
            print(f'    [成功] 已保存至 {output_file.name}'); return True
        except Exception as e:
            print(f'    [写入错误] {e}'); return False
    return False


def main():
    if len(sys.argv)!=2:
        print("用法: python step_generator.py <input_folder_path>"); sys.exit(1)
    folder_path=Path(sys.argv[1])
    if not folder_path.exists() or not folder_path.is_dir():
        print(f"错误: 文件夹不存在: {folder_path}"); sys.exit(1)
    json_files=list(folder_path.glob("*.json"))
    total_files=len(json_files)
    if total_files==0:
        print("未找到 .json 文件。"); sys.exit(0)
    print(f"找到 {total_files} 个 JSON 文件")
    print(f"容差配置: SNAP={SNAP_TOL}, PLANE={PLANE_TOL}, SEW={SEW_TOL}")
    print("-"*50)
    success_count=0; fail_count=0; start_time=time.time()
    for idx, json_file in enumerate(json_files, 1):
        print(f"({idx}/{total_files}) 正在处理: {json_file.name} ...")
        output_file=json_file.with_suffix('.step')
        edges_data, normals_data=load_edges_from_json(json_file)
        if not edges_data:
            fail_count+=1; print("-"*50); continue
        if generate_step_from_edges(edges_data, output_file, face_normals=normals_data):
            success_count+=1
        else:
            fail_count+=1
        print("-"*50)
    duration=time.time()-start_time
    print(f"\n处理完成! 耗时: {duration:.2f}s  成功: {success_count}  失败: {fail_count}")


if __name__=="__main__":
    main()
