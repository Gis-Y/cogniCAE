#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
CAD 序列编解码器 v5
==================
全局固定范围量化，面法线用量化向量表示。

前提: step_to_json.py 预处理时用 --center --scale_to 1000

Token:
  <ms> <me>  模型开始/结束
  <fs> <fe>  面开始/结束
  <fn> nx ny nz  面法线向量 (3个量化整数, [-1,1] -> [0,1023])
  <ln> x1 y1 z1 x2 y2 z2      直线边 (6个量化整数)
  <ac> x1 y1 z1 xm ym zm x2 y2 z2  圆弧边 (9个量化整数)

序列: <ms> <fs> <fn> 0 0 1023 <ln> ... <ac> ... <fe> ... <me>
坐标量化: [-500,500] -> [0,1023], 精度 = 0.978 mm/step
法线量化: [-1,1] -> [0,1023], 精度 = 0.002/step
"""

import json, math
import numpy as np
from typing import List, Dict, Tuple, Optional

DEFAULT_Q = 14
COORD_RANGE = 8000.0  # 坐标范围 [-500, 500]

# ---- 坐标量化 ----

def quantize_coord(val, q=DEFAULT_Q):
    levels = 2**q - 1
    nv = (val + COORD_RANGE) / (2 * COORD_RANGE)
    return max(0, min(levels, round(nv * levels)))

def dequantize_coord(qi, q=DEFAULT_Q):
    levels = 2**q - 1
    return (qi / levels) * (2 * COORD_RANGE) - COORD_RANGE

def quantize_point(p, q=DEFAULT_Q):
    return (quantize_coord(p[0],q), quantize_coord(p[1],q), quantize_coord(p[2],q))

def dequantize_point(qi, q=DEFAULT_Q):
    return (dequantize_coord(qi[0],q), dequantize_coord(qi[1],q), dequantize_coord(qi[2],q))

# ---- 法线量化: [-1, 1] -> [0, levels] ----

def quantize_normal_comp(val, q=DEFAULT_Q):
    levels = 2**q - 1
    nv = (val + 1.0) / 2.0  # [-1,1] -> [0,1]
    return max(0, min(levels, round(nv * levels)))

def dequantize_normal_comp(qi, q=DEFAULT_Q):
    levels = 2**q - 1
    return (qi / levels) * 2.0 - 1.0  # [0,levels] -> [-1,1]

def quantize_normal(n, q=DEFAULT_Q):
    """将单位法线向量量化为3个整数"""
    n = np.asarray(n, dtype=np.float64)
    mag = np.linalg.norm(n)
    if mag > 1e-12:
        n = n / mag
    return (quantize_normal_comp(n[0], q),
            quantize_normal_comp(n[1], q),
            quantize_normal_comp(n[2], q))

def dequantize_normal(qi, q=DEFAULT_Q):
    """将3个量化整数还原为法线向量 (归一化)"""
    nx = dequantize_normal_comp(qi[0], q)
    ny = dequantize_normal_comp(qi[1], q)
    nz = dequantize_normal_comp(qi[2], q)
    mag = math.sqrt(nx*nx + ny*ny + nz*nz)
    if mag > 1e-12:
        return [nx/mag, ny/mag, nz/mag]
    return [0.0, 0.0, 1.0]

# ---- 编码 ----

def encode_face(face_edges, face_normal=None, q=DEFAULT_Q):
    """编码单个面: <fs> <fn> nx ny nz [edges] <fe>"""
    if not face_edges:
        return None

    # 法线: 优先用 face_normal，否则从边的 normal 字段推断
    fn = face_normal
    if fn is None:
        for e in face_edges:
            if 'normal' in e and e['normal']:
                fn = e['normal']; break
    if fn is None:
        fn = [0.0, 0.0, 1.0]

    qn = quantize_normal(fn, q)

    # 编码边
    edge_tokens = []
    for e in face_edges:
        q1 = quantize_point(e['p1'], q)
        q2 = quantize_point(e['p2'], q)
        if e.get('type', 'line') == 'line':
            if q1 == q2:
                continue
            edge_tokens.append(f"<ln> {q1[0]} {q1[1]} {q1[2]} {q2[0]} {q2[1]} {q2[2]}")
        elif e.get('type') == 'arc' and 'pm' in e:
            qm = quantize_point(e['pm'], q)
            edge_tokens.append(f"<ac> {q1[0]} {q1[1]} {q1[2]} {qm[0]} {qm[1]} {qm[2]} {q2[0]} {q2[1]} {q2[2]}")

    if not edge_tokens:
        return None

    return f"<fs> <fn> {qn[0]} {qn[1]} {qn[2]} " + " ".join(edge_tokens) + " <fe>"

def encode_model(raw_json, q=DEFAULT_Q):
    """编码完整模型: <ms> [faces] <me>"""
    all_face_edges = raw_json.get('all_face_edges', [])
    if not all_face_edges:
        return None
    face_normals = raw_json.get('face_normals', [None] * len(all_face_edges))
    seqs = []
    for i, edges in enumerate(all_face_edges):
        fn = face_normals[i] if i < len(face_normals) else None
        s = encode_face(edges, face_normal=fn, q=q)
        if s:
            seqs.append(s)
    if not seqs:
        return None
    return "<ms> " + " ".join(seqs) + " <me>"

# ---- 解码 ----

def _parse_tokens(s):
    return s.strip().split()

def decode_face(tokens, pos, q=DEFAULT_Q):
    """
    解码单个面
    Returns: (face_edges, next_pos, face_normal)
    """
    if pos >= len(tokens) or tokens[pos] != '<fs>':
        return None, pos, None
    pos += 1

    # 解析 <fn> nx ny nz
    face_normal = None
    if pos < len(tokens) and tokens[pos] == '<fn>':
        pos += 1
        try:
            qnx, qny, qnz = int(tokens[pos]), int(tokens[pos+1]), int(tokens[pos+2])
            face_normal = dequantize_normal((qnx, qny, qnz), q)
            pos += 3
        except (IndexError, ValueError):
            pass

    # 解析边
    edges = []
    while pos < len(tokens) and tokens[pos] != '<fe>':
        tok = tokens[pos]
        if tok == '<ln>':
            try:
                vals = [int(tokens[pos+1+i]) for i in range(6)]
                pos += 7
            except (IndexError, ValueError):
                pos += 1; continue
            p1 = dequantize_point(vals[0:3], q)
            p2 = dequantize_point(vals[3:6], q)
            edges.append({'type': 'line', 'p1': p1, 'p2': p2})
        elif tok == '<ac>':
            try:
                vals = [int(tokens[pos+1+i]) for i in range(9)]
                pos += 10
            except (IndexError, ValueError):
                pos += 1; continue
            p1 = dequantize_point(vals[0:3], q)
            pm = dequantize_point(vals[3:6], q)
            p2 = dequantize_point(vals[6:9], q)
            edges.append({'type': 'arc', 'p1': p1, 'pm': pm, 'p2': p2})
        else:
            pos += 1

    if pos < len(tokens) and tokens[pos] == '<fe>':
        pos += 1

    return (edges if edges else None), pos, face_normal

def decode_model(seq_str, q=DEFAULT_Q):
    """
    解码完整模型
    Returns: {"all_face_edges": [...], "face_normals": [...]}
    """
    tokens = _parse_tokens(seq_str)
    try: start = tokens.index('<ms>')
    except ValueError: start = 0
    try: end = tokens.index('<me>')
    except ValueError: end = len(tokens)

    all_face_edges, face_normals = [], []
    pos = start + 1
    while pos < end:
        if tokens[pos] == '<fs>':
            edges, pos, fn = decode_face(tokens, pos, q=q)
            if edges:
                all_face_edges.append(edges)
                face_normals.append(fn)
        else:
            pos += 1

    if not all_face_edges:
        return None
    return {'all_face_edges': all_face_edges, 'face_normals': face_normals}

# ---- 统计 ----

def sequence_stats(seq_str):
    tokens = _parse_tokens(seq_str)
    return {
        'n_tokens': len(tokens),
        'n_faces': tokens.count('<fs>'),
        'n_lines': tokens.count('<ln>'),
        'n_arcs': tokens.count('<ac>'),
        'n_edges': tokens.count('<ln>') + tokens.count('<ac>'),
    }

def precision_report(raw_json, q=DEFAULT_Q):
    levels = 2**q - 1
    prec = 2 * COORD_RANGE / levels
    n_faces = len(raw_json.get('all_face_edges', []))
    oor = 0
    for edges in raw_json.get('all_face_edges', []):
        for e in edges:
            for k in ['p1', 'p2', 'pm']:
                if k in e:
                    for v in e[k]:
                        if abs(v) > COORD_RANGE:
                            oor += 1
    r = {'q': q, 'levels': levels+1, 'precision_per_axis_mm': round(prec, 4),
         'normal_precision': round(2.0/levels, 6),
         'n_faces': n_faces, 'out_of_range_coords': oor,
         'worst_precision_mm': round(prec*1.732, 4), 'avg_precision_mm': round(prec, 4)}
    if oor:
        r['warning'] = f'{oor} coords out of range, run --center --scale_to 1000 first'
    return r

def roundtrip_error(raw_json, q=DEFAULT_Q):
    seq = encode_model(raw_json, q=q)
    if seq is None:
        return {'error': 'encode_failed'}
    stats = sequence_stats(seq)
    restored = decode_model(seq, q=q)
    if restored is None:
        return {'error': 'decode_failed', 'encode_tokens': stats['n_tokens']}

    orig, rest = raw_json['all_face_edges'], restored['all_face_edges']
    errors = []
    for fi in range(min(len(orig), len(rest))):
        for ei in range(min(len(orig[fi]), len(rest[fi]))):
            for key in ['p1', 'p2', 'pm']:
                if key in orig[fi][ei] and key in rest[fi][ei]:
                    errors.append(float(np.linalg.norm(
                        np.array(orig[fi][ei][key]) - np.array(rest[fi][ei][key]))))

    # 法线闭环误差
    ofn = raw_json.get('face_normals', [])
    rfn = restored.get('face_normals', [])
    fn_errors = []
    for i in range(min(len(ofn), len(rfn))):
        if ofn[i] and rfn[i]:
            on = np.array(ofn[i]); rn = np.array(rfn[i])
            on = on / max(np.linalg.norm(on), 1e-12)
            rn = rn / max(np.linalg.norm(rn), 1e-12)
            angle = math.degrees(math.acos(max(-1, min(1, float(np.dot(on, rn))))))
            fn_errors.append(angle)

    return {
        'max_error': max(errors) if errors else 0,
        'avg_error': sum(errors)/len(errors) if errors else 0,
        'n_points': len(errors),
        'n_orig_faces': len(orig), 'n_restored_faces': len(rest),
        'normal_max_angle_deg': max(fn_errors) if fn_errors else 0,
        'normal_avg_angle_deg': sum(fn_errors)/len(fn_errors) if fn_errors else 0,
        'encode_tokens': stats['n_tokens'], 'encode_edges': stats['n_edges'],
    }

if __name__ == '__main__':
    import sys
    if len(sys.argv) < 2:
        print("python cad_sequence.py <json_file> [q_bits]"); sys.exit(1)
    with open(sys.argv[1]) as f: raw = json.load(f)
    q = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_Q
    r = precision_report(raw, q=q)
    print(f"coord precision: {r['precision_per_axis_mm']}mm, normal precision: {r['normal_precision']}")
    if 'warning' in r: print(f"WARNING: {r['warning']}")
    seq = encode_model(raw, q=q)
    if seq:
        s = sequence_stats(seq)
        print(f"tokens: {s['n_tokens']}, faces: {s['n_faces']}, edges: {s['n_edges']}")
        print(f"seq: {seq[:300]}...")
        e = roundtrip_error(raw, q=q)
        print(f"coord: max={e['max_error']:.4f}mm avg={e['avg_error']:.4f}mm")
        print(f"normal: max_angle={e['normal_max_angle_deg']:.2f}deg avg={e['normal_avg_angle_deg']:.2f}deg")