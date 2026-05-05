#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Topology-explicit BRep sequence codec.

Format:
  <ms>
  <vs> <v> vid x y z ... <ve>
  <es> <e> eid <ln> v1 v2 | <e> eid <ac> v1 xm ym zm v2 ... <ee>
  <fs> <fn> nx ny nz <loop> +eid -eid ... <fe>
  <me>

The codec keeps the original v1 JSON shape:
  {"all_face_edges": [[{"type": "line", "p1": ..., "p2": ...}, ...]],
   "face_normals": [...]}
so existing STEP generation and evaluation code can consume decoded output.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np

from cad_sequence import (
    COORD_RANGE,
    DEFAULT_Q,
    dequantize_normal,
    dequantize_point,
    precision_report,
    quantize_normal,
    quantize_point,
)

SPECIAL_TOKENS = [
    "<ms>", "<me>", "<vs>", "<ve>", "<v>", "<es>", "<ee>", "<e>",
    "<fs>", "<fe>", "<fn>", "<loop>", "<ln>", "<ac>", "<hp>",
]

QPoint = Tuple[int, int, int]
ARC_META_STEP = 0.001


@dataclass(frozen=True)
class EdgeDef:
    edge_type: str
    start_vid: int
    end_vid: int
    mid_q: Optional[QPoint] = None
    center_q: Optional[QPoint] = None
    normal_q: Optional[QPoint] = None
    radius_q: Optional[int] = None
    center_hp_q: Optional[QPoint] = None
    radius_hp_q: Optional[int] = None


def _point_key(p: Iterable[float], q: int) -> QPoint:
    return tuple(quantize_point(p, q=q))


def _coord_step(q: int) -> float:
    return (2.0 * COORD_RANGE) / (2**q - 1)


def _unbounded_coord_key(val: float, q: int) -> int:
    return int(round(float(val) / _coord_step(q)))


def _unbounded_point_key(p: Iterable[float], q: int) -> QPoint:
    return tuple(_unbounded_coord_key(v, q) for v in p)


def _dequantize_unbounded_coord(qi: int, q: int) -> float:
    return float(qi) * _coord_step(q)


def _dequantize_unbounded_point(qp: QPoint, q: int) -> List[float]:
    return [_dequantize_unbounded_coord(v, q) for v in qp]


def _arc_hp_coord_key(val: float) -> int:
    return int(round(float(val) / ARC_META_STEP))


def _arc_hp_point_key(p: Iterable[float]) -> QPoint:
    return tuple(_arc_hp_coord_key(v) for v in p)


def _dequantize_arc_hp_coord(qi: int) -> float:
    return float(qi) * ARC_META_STEP


def _dequantize_arc_hp_point(qp: QPoint) -> List[float]:
    return [_dequantize_arc_hp_coord(v) for v in qp]


def _face_center_key(face_edges: List[dict], q: int) -> QPoint:
    pts: List[QPoint] = []
    for edge in face_edges:
        pts.append(_point_key(edge["p1"], q))
        pts.append(_point_key(edge["p2"], q))
        if edge.get("type") == "arc" and "pm" in edge:
            pts.append(_point_key(edge["pm"], q))
    if not pts:
        return (0, 0, 0)
    return tuple(round(sum(p[i] for p in pts) / len(pts)) for i in range(3))


def _face_area_hint(face_edges: List[dict]) -> float:
    pts = []
    for edge in face_edges:
        pts.append(edge.get("p1"))
    pts = [p for p in pts if p is not None]
    if len(pts) < 3:
        return 0.0
    arr = np.asarray(pts, dtype=np.float64)
    center = arr.mean(axis=0)
    area_vec = np.zeros(3)
    for i in range(len(arr)):
        area_vec += np.cross(arr[i] - center, arr[(i + 1) % len(arr)] - center)
    return float(np.linalg.norm(area_vec) * 0.5)


def _dist(a: Iterable[float], b: Iterable[float]) -> float:
    av = list(a)
    bv = list(b)
    return math.sqrt(sum((av[i] - bv[i]) ** 2 for i in range(3)))


def _stable_arc_midpoint(p1: List[float], pm: List[float], p2: List[float],
                         center: Optional[List[float]], radius: Optional[float]) -> List[float]:
    if center is None or radius is None or radius <= 1e-9:
        return pm
    v1 = [p1[i] - center[i] for i in range(3)]
    v2 = [p2[i] - center[i] for i in range(3)]
    l1 = math.sqrt(sum(v * v for v in v1))
    l2 = math.sqrt(sum(v * v for v in v2))
    if l1 <= 1e-9 or l2 <= 1e-9:
        return pm
    u1 = [v / l1 for v in v1]
    u2 = [v / l2 for v in v2]
    bis = [u1[i] + u2[i] for i in range(3)]
    bl = math.sqrt(sum(v * v for v in bis))
    if bl <= 1e-9:
        bis = [pm[i] - center[i] for i in range(3)]
        bl = math.sqrt(sum(v * v for v in bis))
    if bl <= 1e-9:
        return pm
    minor = [center[i] + radius * bis[i] / bl for i in range(3)]
    major = [center[i] - radius * bis[i] / bl for i in range(3)]
    return minor if _dist(minor, pm) <= _dist(major, pm) else major


def _normalize_edge_key(edge_type: str, v1: int, v2: int,
                        mid_q: Optional[QPoint]) -> Tuple:
    lo, hi = (v1, v2) if v1 <= v2 else (v2, v1)
    if edge_type == "arc":
        return ("arc", lo, hi, mid_q or (0, 0, 0))
    return ("line", lo, hi)


def _edge_from_key(key: Tuple, meta: Optional[dict] = None) -> EdgeDef:
    meta = meta or {}
    if key[0] == "arc":
        return EdgeDef(
            "arc",
            int(key[1]),
            int(key[2]),
            tuple(key[3]),
            meta.get("center_q"),
            meta.get("normal_q"),
            meta.get("radius_q"),
            meta.get("center_hp_q"),
            meta.get("radius_hp_q"),
        )
    return EdgeDef("line", int(key[1]), int(key[2]), None)


def _edge_sort_key(key: Tuple) -> Tuple:
    kind_rank = 0 if key[0] == "line" else 1
    if key[0] == "arc":
        return (kind_rank, key[1], key[2], key[3])
    return (kind_rank, key[1], key[2], (0, 0, 0))


def _signed_ref(edge_def: EdgeDef, original_v1: int, original_v2: int, eid: int) -> str:
    if edge_def.start_vid == original_v1 and edge_def.end_vid == original_v2:
        return f"+{eid}"
    if edge_def.start_vid == original_v2 and edge_def.end_vid == original_v1:
        return f"-{eid}"
    return f"+{eid}"


def _arc_meta(edge: dict, edge_start_vid: int, original_v1: int, q: int) -> dict:
    meta = {}
    if "center" in edge and edge.get("center") is not None:
        meta["center_q"] = _unbounded_point_key(edge["center"], q)
        meta["center_hp_q"] = _arc_hp_point_key(edge["center"])
    if "radius" in edge and edge.get("radius") is not None:
        meta["radius_q"] = _unbounded_coord_key(edge["radius"], q)
        meta["radius_hp_q"] = _arc_hp_coord_key(edge["radius"])
    normal = edge.get("normal")
    if normal is not None:
        normal = list(normal)
        if original_v1 != edge_start_vid:
            normal = [-v for v in normal]
        meta["normal_q"] = quantize_normal(normal, q=q)
    return meta


def encode_model(raw_json: dict, q: int = DEFAULT_Q) -> Optional[str]:
    all_face_edges = raw_json.get("all_face_edges", [])
    if not all_face_edges:
        return None

    face_normals = raw_json.get("face_normals", [None] * len(all_face_edges))

    vertex_keys = set()
    vertex_points_by_q: Dict[QPoint, List[List[float]]] = {}
    for face_edges in all_face_edges:
        for edge in face_edges:
            if "p1" in edge:
                qpt = _point_key(edge["p1"], q)
                vertex_keys.add(qpt)
                vertex_points_by_q.setdefault(qpt, []).append(list(map(float, edge["p1"])))
            if "p2" in edge:
                qpt = _point_key(edge["p2"], q)
                vertex_keys.add(qpt)
                vertex_points_by_q.setdefault(qpt, []).append(list(map(float, edge["p2"])))
    if not vertex_keys:
        return None

    vertices = sorted(vertex_keys)
    vid_by_q = {pt: i + 1 for i, pt in enumerate(vertices)}
    vertex_hp_by_q = {}
    for qpt, pts in vertex_points_by_q.items():
        arr = np.asarray(pts, dtype=np.float64)
        vertex_hp_by_q[qpt] = _arc_hp_point_key(arr.mean(axis=0))

    edge_keys = set()
    edge_meta_by_key: Dict[Tuple, dict] = {}
    face_records = []
    for face_idx, face_edges in enumerate(all_face_edges):
        loop_records = []
        for edge in face_edges:
            edge_type = edge.get("type", "line")
            if edge_type not in ("line", "arc"):
                continue
            if "p1" not in edge or "p2" not in edge:
                continue
            q1 = _point_key(edge["p1"], q)
            q2 = _point_key(edge["p2"], q)
            if q1 == q2:
                continue
            v1 = vid_by_q[q1]
            v2 = vid_by_q[q2]
            mid_q = _point_key(edge["pm"], q) if edge_type == "arc" and "pm" in edge else None
            key = _normalize_edge_key(edge_type, v1, v2, mid_q)
            edge_keys.add(key)
            if edge_type == "arc" and key not in edge_meta_by_key:
                edge_meta_by_key[key] = _arc_meta(edge, min(v1, v2), v1, q)
            loop_records.append((key, v1, v2))
        if not loop_records:
            continue
        normal = face_normals[face_idx] if face_idx < len(face_normals) else None
        qn = quantize_normal(normal or [0.0, 0.0, 1.0], q=q)
        center_key = _face_center_key(face_edges, q)
        area_hint = _face_area_hint(face_edges)
        face_records.append({
            "normal": qn,
            "loop_records": loop_records,
            "sort_key": (qn, center_key, round(area_hint, 6), face_idx),
        })

    if not edge_keys or not face_records:
        return None

    sorted_edge_keys = sorted(edge_keys, key=_edge_sort_key)
    edge_id_by_key = {key: i + 1 for i, key in enumerate(sorted_edge_keys)}
    edges = [_edge_from_key(key, edge_meta_by_key.get(key)) for key in sorted_edge_keys]

    tokens: List[str] = ["<ms>", "<vs>"]
    for vid, (x, y, z) in enumerate(vertices, start=1):
        tokens += ["<v>", str(vid), str(x), str(y), str(z)]
        hx, hy, hz = vertex_hp_by_q.get((x, y, z), (0, 0, 0))
        tokens += ["<hp>", str(hx), str(hy), str(hz)]
    tokens.append("<ve>")

    tokens.append("<es>")
    for eid, edge in enumerate(edges, start=1):
        tokens += ["<e>", str(eid)]
        if edge.edge_type == "arc":
            mx, my, mz = edge.mid_q or (0, 0, 0)
            tokens += ["<ac>", str(edge.start_vid), str(mx), str(my), str(mz), str(edge.end_vid)]
            if edge.center_q is not None or edge.normal_q is not None or edge.radius_q is not None:
                cx, cy, cz = edge.center_q or (0, 0, 0)
                nx, ny, nz = edge.normal_q or quantize_normal([0.0, 0.0, 1.0], q=q)
                tokens += [str(cx), str(cy), str(cz), str(nx), str(ny), str(nz), str(edge.radius_q or 0)]
                if edge.center_hp_q is not None or edge.radius_hp_q is not None:
                    hcx, hcy, hcz = edge.center_hp_q or (0, 0, 0)
                    tokens += ["<hp>", str(hcx), str(hcy), str(hcz), str(edge.radius_hp_q or 0)]
        else:
            tokens += ["<ln>", str(edge.start_vid), str(edge.end_vid)]
    tokens.append("<ee>")

    for rec in sorted(face_records, key=lambda r: r["sort_key"]):
        nx, ny, nz = rec["normal"]
        tokens += ["<fs>", "<fn>", str(nx), str(ny), str(nz), "<loop>"]
        for key, original_v1, original_v2 in rec["loop_records"]:
            edge_def = _edge_from_key(key, edge_meta_by_key.get(key))
            eid = edge_id_by_key[key]
            tokens.append(_signed_ref(edge_def, original_v1, original_v2, eid))
        tokens.append("<fe>")

    tokens += ["<me>"]
    return " ".join(tokens)


def _parse_int(tok: str) -> Optional[int]:
    try:
        return int(tok)
    except (TypeError, ValueError):
        return None


def _parse_ref(tok: str) -> Optional[Tuple[int, int]]:
    if not tok:
        return None
    sign = 1
    if tok[0] == "+":
        tok = tok[1:]
    elif tok[0] == "-":
        sign = -1
        tok = tok[1:]
    val = _parse_int(tok)
    if val is None:
        return None
    return sign, val


def decode_model(seq_str: str, q: int = DEFAULT_Q, strict: bool = False) -> Optional[dict]:
    tokens = seq_str.strip().split()
    if not tokens:
        return None
    errors: List[str] = []

    vertices: Dict[int, QPoint] = {}
    vertices_hp: Dict[int, QPoint] = {}
    edges: Dict[int, EdgeDef] = {}
    faces: List[List[dict]] = []
    normals: List[List[float]] = []

    pos = 0
    if "<ms>" in tokens:
        pos = tokens.index("<ms>") + 1

    while pos < len(tokens):
        tok = tokens[pos]
        if tok == "<vs>":
            pos += 1
            while pos < len(tokens) and tokens[pos] != "<ve>":
                if tokens[pos] != "<v>" or pos + 4 >= len(tokens):
                    errors.append("invalid_vertex_record")
                    pos += 1
                    continue
                vid = _parse_int(tokens[pos + 1])
                vals = [_parse_int(tokens[pos + i]) for i in range(2, 5)]
                if vid is not None and all(v is not None for v in vals):
                    vertices[vid] = tuple(vals)  # type: ignore[arg-type]
                else:
                    errors.append("invalid_vertex_value")
                pos += 5
                if pos + 3 < len(tokens) and tokens[pos] == "<hp>":
                    hp = [_parse_int(tokens[pos + i]) for i in range(1, 4)]
                    if vid is not None and all(v is not None for v in hp):
                        vertices_hp[vid] = tuple(hp)  # type: ignore[arg-type]
                    else:
                        errors.append("invalid_vertex_hp_value")
                    pos += 4
            pos += 1
        elif tok == "<es>":
            pos += 1
            while pos < len(tokens) and tokens[pos] != "<ee>":
                if tokens[pos] != "<e>" or pos + 3 >= len(tokens):
                    errors.append("invalid_edge_record")
                    pos += 1
                    continue
                eid = _parse_int(tokens[pos + 1])
                kind = tokens[pos + 2]
                if kind == "<ln>" and pos + 4 < len(tokens):
                    v1 = _parse_int(tokens[pos + 3])
                    v2 = _parse_int(tokens[pos + 4])
                    if eid is not None and v1 in vertices and v2 in vertices:
                        edges[eid] = EdgeDef("line", v1, v2)
                    else:
                        errors.append("invalid_line_edge_ref")
                    pos += 5
                elif kind == "<ac>" and pos + 7 < len(tokens):
                    v1 = _parse_int(tokens[pos + 3])
                    mid = tuple(_parse_int(tokens[pos + i]) for i in range(4, 7))
                    v2 = _parse_int(tokens[pos + 7])
                    center_q = normal_q = radius_q = None
                    center_hp_q = radius_hp_q = None
                    next_pos = pos + 8
                    extra = [_parse_int(tokens[pos + i]) if pos + i < len(tokens) else None
                             for i in range(8, 15)]
                    if len(extra) == 7 and all(v is not None for v in extra):
                        center_q = tuple(extra[0:3])
                        normal_q = tuple(extra[3:6])
                        radius_q = extra[6]
                        next_pos = pos + 15
                        if next_pos + 4 < len(tokens) and tokens[next_pos] == "<hp>":
                            hp = [_parse_int(tokens[next_pos + i]) for i in range(1, 5)]
                            if all(v is not None for v in hp):
                                center_hp_q = tuple(hp[0:3])
                                radius_hp_q = hp[3]
                                next_pos += 5
                    if (eid is not None and v1 in vertices and v2 in vertices
                            and all(m is not None for m in mid)):
                        edges[eid] = EdgeDef(
                            "arc", v1, v2, mid, center_q, normal_q, radius_q,
                            center_hp_q, radius_hp_q,
                        )  # type: ignore[arg-type]
                    else:
                        errors.append("invalid_arc_edge_ref")
                    pos = next_pos
                else:
                    errors.append("invalid_edge_kind")
                    pos += 1
            pos += 1
        elif tok == "<fs>":
            pos += 1
            face_normal = [0.0, 0.0, 1.0]
            if pos < len(tokens) and tokens[pos] == "<fn>" and pos + 3 < len(tokens):
                qn = [_parse_int(tokens[pos + i]) for i in range(1, 4)]
                if all(v is not None for v in qn):
                    face_normal = dequantize_normal(tuple(qn), q=q)  # type: ignore[arg-type]
                else:
                    errors.append("invalid_face_normal")
                pos += 4
            if pos < len(tokens) and tokens[pos] == "<loop>":
                pos += 1
            face_edges = []
            while pos < len(tokens) and tokens[pos] != "<fe>":
                ref = _parse_ref(tokens[pos])
                pos += 1
                if ref is None:
                    errors.append("invalid_loop_ref")
                    continue
                sign, eid = ref
                edge = edges.get(eid)
                if edge is None:
                    errors.append("unknown_edge_ref")
                    continue
                start_vid, end_vid = edge.start_vid, edge.end_vid
                if sign < 0:
                    start_vid, end_vid = end_vid, start_vid
                p1 = (_dequantize_arc_hp_point(vertices_hp[start_vid])
                      if start_vid in vertices_hp else dequantize_point(vertices[start_vid], q=q))
                p2 = (_dequantize_arc_hp_point(vertices_hp[end_vid])
                      if end_vid in vertices_hp else dequantize_point(vertices[end_vid], q=q))
                if edge.edge_type == "arc":
                    mid = dequantize_point(edge.mid_q or (0, 0, 0), q=q)
                    if edge.center_hp_q is not None:
                        center = _dequantize_arc_hp_point(edge.center_hp_q)
                    else:
                        center = _dequantize_unbounded_point(edge.center_q, q) if edge.center_q is not None else None
                    if edge.radius_hp_q is not None:
                        radius = _dequantize_arc_hp_coord(edge.radius_hp_q)
                    else:
                        radius = _dequantize_unbounded_coord(edge.radius_q, q) if edge.radius_q is not None else None
                    mid = _stable_arc_midpoint(p1, mid, p2, center, radius)
                    arc = {
                        "type": "arc",
                        "p1": p1,
                        "pm": mid,
                        "p2": p2,
                    }
                    if center is not None:
                        arc["center"] = center
                    if radius is not None:
                        arc["radius"] = radius
                    if edge.normal_q is not None:
                        normal = dequantize_normal(edge.normal_q, q=q)
                        if sign < 0:
                            normal = [-v for v in normal]
                        arc["normal"] = normal
                    face_edges.append(arc)
                else:
                    face_edges.append({"type": "line", "p1": p1, "p2": p2})
            if pos < len(tokens) and tokens[pos] == "<fe>":
                pos += 1
            if face_edges:
                faces.append(face_edges)
                normals.append(face_normal)
        elif tok == "<me>":
            break
        else:
            pos += 1

    if strict and errors:
        return None
    if not faces:
        return None
    return {"all_face_edges": faces, "face_normals": normals, "decode_errors": errors}


def validate_sequence(seq_str: str, q: int = DEFAULT_Q) -> dict:
    decoded = decode_model(seq_str, q=q, strict=False)
    if decoded is None:
        return {"valid": False, "errors": ["decode_failed"]}
    errors = decoded.get("decode_errors", [])
    return {
        "valid": len(errors) == 0,
        "errors": errors,
        "n_faces": len(decoded.get("all_face_edges", [])),
        "n_edges": sum(len(f) for f in decoded.get("all_face_edges", [])),
    }


def sequence_stats(seq_str: str) -> dict:
    tokens = seq_str.strip().split()
    edge_count = tokens.count("<e>")
    loop_refs = 0
    in_loop = False
    for tok in tokens:
        if tok == "<loop>":
            in_loop = True
            continue
        if tok == "<fe>":
            in_loop = False
            continue
        if in_loop and (tok.startswith("+") or tok.startswith("-")):
            loop_refs += 1
    return {
        "n_tokens": len(tokens),
        "n_vertices": tokens.count("<v>"),
        "n_global_edges": edge_count,
        "n_faces": tokens.count("<fs>"),
        "n_lines": tokens.count("<ln>"),
        "n_arcs": tokens.count("<ac>"),
        "n_edges": edge_count,
        "n_loop_refs": loop_refs,
    }


def roundtrip_error(raw_json: dict, q: int = DEFAULT_Q) -> dict:
    seq = encode_model(raw_json, q=q)
    if seq is None:
        return {"error": "encode_failed"}
    restored = decode_model(seq, q=q)
    if restored is None:
        return {"error": "decode_failed", "encode_tokens": sequence_stats(seq)["n_tokens"]}

    # v2 may reorder faces and edges. Compare as point clouds for a stable codec check.
    def collect_points(data: dict) -> np.ndarray:
        pts = []
        for face in data.get("all_face_edges", []):
            for edge in face:
                for key in ("p1", "p2", "pm"):
                    if key in edge:
                        pts.append(edge[key])
        return np.asarray(pts, dtype=np.float64) if pts else np.zeros((0, 3))

    orig_pts = collect_points(raw_json)
    rest_pts = collect_points(restored)
    errors = []
    if len(orig_pts) and len(rest_pts):
        for pt in orig_pts:
            errors.append(float(np.linalg.norm(rest_pts - pt, axis=1).min()))

    stats = sequence_stats(seq)
    return {
        "max_error": max(errors) if errors else 0,
        "avg_error": sum(errors) / len(errors) if errors else 0,
        "n_points": len(errors),
        "n_orig_faces": len(raw_json.get("all_face_edges", [])),
        "n_restored_faces": len(restored.get("all_face_edges", [])),
        "decode_errors": restored.get("decode_errors", []),
        "encode_tokens": stats["n_tokens"],
        "encode_edges": stats["n_edges"],
        "encode_vertices": stats["n_vertices"],
    }


if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        print("python cad_sequence_v2.py <json_file> [q_bits]")
        sys.exit(1)
    with open(sys.argv[1], "r", encoding="utf-8") as f:
        raw = json.load(f)
    q_bits = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_Q
    seq = encode_model(raw, q=q_bits)
    if seq is None:
        print("encode failed")
        sys.exit(1)
    print(json.dumps(precision_report(raw, q=q_bits), ensure_ascii=False, indent=2))
    print(json.dumps(sequence_stats(seq), ensure_ascii=False, indent=2))
    print(seq[:500] + ("..." if len(seq) > 500 else ""))
    print(json.dumps(roundtrip_error(raw, q=q_bits), ensure_ascii=False, indent=2))
