#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Dataset statistics for CurtainWall2STEP-style JSON/image pairs.

This script is independent from dataset construction. It recursively scans the
normalized JSON root, optionally matches drawing images, encodes each sample in
v1/v2, and reports benchmark-ready statistics: topology complexity, arc ratio,
token length distribution, project counts, and simple/medium/hard difficulty.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


IMAGE_EXTENSIONS = [".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"]


def _ensure_train_on_path() -> None:
    script_dir = Path(__file__).resolve().parent
    if str(script_dir) not in sys.path:
        sys.path.insert(0, str(script_dir))


def _iter_json_files(json_root: Path, limit_subdirs: set[str] | None = None):
    for path in sorted(json_root.rglob("*.json")):
        if path.name.startswith("_"):
            continue
        rel = path.relative_to(json_root)
        subdir = str(rel.parent) if str(rel.parent) != "." else ""
        if limit_subdirs and subdir not in limit_subdirs:
            continue
        yield path, subdir


def _sample_id(subdir: str, json_path: Path) -> str:
    return f"{subdir}__{json_path.stem}" if subdir else json_path.stem


def _sheet_name(json_stem: str) -> str | None:
    m = re.search(r"(\d+)$", json_stem)
    if not m:
        return None
    return f"sheet_{int(m.group(1)):02d}"


def _find_image(img_root: Path | None, subdir: str, json_stem: str) -> Path | None:
    if img_root is None:
        return None
    sheet = _sheet_name(json_stem)
    if not sheet:
        return None
    folder = img_root / subdir if subdir else img_root
    for ext in IMAGE_EXTENSIONS:
        path = folder / f"{sheet}{ext}"
        if path.exists():
            return path
    return None


def _codec(representation: str):
    if representation == "v2":
        from cad_sequence_v2 import encode_model, sequence_stats
    else:
        from cad_sequence import encode_model, sequence_stats
    return encode_model, sequence_stats


def _qpoint(point: Any, q: int) -> tuple[int, int, int]:
    from cad_sequence import quantize_point

    return tuple(quantize_point(point, q=q))


def _edge_key(edge: dict[str, Any], q: int) -> tuple[Any, ...] | None:
    if "p1" not in edge or "p2" not in edge:
        return None
    edge_type = edge.get("type", "line")
    if edge_type not in ("line", "arc"):
        return None
    p1 = _qpoint(edge["p1"], q)
    p2 = _qpoint(edge["p2"], q)
    if p1 == p2:
        return None
    lo, hi = (p1, p2) if p1 <= p2 else (p2, p1)
    if edge_type == "arc":
        mid = _qpoint(edge["pm"], q) if "pm" in edge else (0, 0, 0)
        return ("arc", lo, hi, mid)
    return ("line", lo, hi)


def topology_stats(data: dict[str, Any], q: int) -> dict[str, Any]:
    faces = data.get("all_face_edges", [])
    vertices = set()
    edges = set()
    n_loop_refs = 0
    n_lines = 0
    n_arcs = 0
    n_degenerate = 0
    bbox_pts = []

    for face in faces:
        for edge in face:
            key = _edge_key(edge, q=q)
            if key is None:
                if "p1" in edge and "p2" in edge:
                    try:
                        if _qpoint(edge["p1"], q) == _qpoint(edge["p2"], q):
                            n_degenerate += 1
                    except Exception:
                        pass
                continue
            edge_type = key[0]
            edges.add(key)
            vertices.add(key[1])
            vertices.add(key[2])
            n_loop_refs += 1
            if edge_type == "arc":
                n_arcs += 1
            else:
                n_lines += 1

            for pkey in ("p1", "p2", "pm"):
                if pkey in edge:
                    try:
                        bbox_pts.append([float(v) for v in edge[pkey]])
                    except Exception:
                        pass

    bbox = None
    if bbox_pts:
        mins = [min(p[i] for p in bbox_pts) for i in range(3)]
        maxs = [max(p[i] for p in bbox_pts) for i in range(3)]
        bbox = {
            "xlen": maxs[0] - mins[0],
            "ylen": maxs[1] - mins[1],
            "zlen": maxs[2] - mins[2],
            "diag": math.sqrt(sum((maxs[i] - mins[i]) ** 2 for i in range(3))),
        }

    return {
        "n_faces": len(faces),
        "n_global_edges": len(edges),
        "n_vertices": len(vertices),
        "n_loop_refs": n_loop_refs,
        "n_lines": n_lines,
        "n_arcs": n_arcs,
        "arc_ratio": n_arcs / max(1, n_loop_refs),
        "n_degenerate_edges_q": n_degenerate,
        "bbox": bbox,
    }


def difficulty_from_stats(topo: dict[str, Any], seq_stats: dict[str, Any]) -> str:
    n_faces = seq_stats.get("n_faces", topo.get("n_faces", 0))
    n_edges = seq_stats.get("n_edges", seq_stats.get("n_global_edges", topo.get("n_global_edges", 0)))
    n_arcs = seq_stats.get("n_arcs", topo.get("n_arcs", 0))
    n_tokens = seq_stats.get("n_tokens", 0)
    arc_ratio = n_arcs / max(1, n_edges)
    if n_faces <= 6 and n_edges <= 24 and n_tokens <= 700 and arc_ratio <= 0.1:
        return "simple"
    if n_faces <= 16 and n_edges <= 80 and n_tokens <= 2200 and arc_ratio <= 0.3:
        return "medium"
    return "hard"


def _percentile(values: list[float | int | None], p: float) -> float | None:
    vals = sorted(float(v) for v in values if v is not None and math.isfinite(float(v)))
    if not vals:
        return None
    if len(vals) == 1:
        return round(vals[0], 6)
    k = (len(vals) - 1) * p / 100.0
    lo = math.floor(k)
    hi = math.ceil(k)
    if lo == hi:
        return round(vals[lo], 6)
    return round(vals[lo] * (hi - k) + vals[hi] * (k - lo), 6)


def _dist(values: list[float | int | None]) -> dict[str, Any]:
    vals = [float(v) for v in values if v is not None and math.isfinite(float(v))]
    if not vals:
        return {"count": 0}
    return {
        "count": len(vals),
        "min": round(min(vals), 6),
        "mean": round(sum(vals) / len(vals), 6),
        "median": _percentile(vals, 50),
        "p90": _percentile(vals, 90),
        "p95": _percentile(vals, 95),
        "max": round(max(vals), 6),
    }


def evaluate_sample(json_path: Path, subdir: str, img_root: Path | None,
                    q: int, representations: list[str]) -> dict[str, Any]:
    sid = _sample_id(subdir, json_path)
    rec: dict[str, Any] = {
        "id": sid,
        "project_id": subdir or "root",
        "json": str(json_path),
    }
    img = _find_image(img_root, subdir, json_path.stem)
    rec["image"] = str(img) if img else None
    rec["has_image"] = img is not None

    try:
        with open(json_path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except Exception as exc:
        rec["error"] = f"json_read_failed: {exc}"
        return rec

    topo = topology_stats(data, q=q)
    rec.update({
        "n_faces": topo["n_faces"],
        "n_global_edges": topo["n_global_edges"],
        "n_vertices": topo["n_vertices"],
        "n_loop_refs": topo["n_loop_refs"],
        "n_lines": topo["n_lines"],
        "n_arcs": topo["n_arcs"],
        "arc_ratio": round(topo["arc_ratio"], 6),
        "n_degenerate_edges_q": topo["n_degenerate_edges_q"],
        "bbox_diag": round(topo["bbox"]["diag"], 6) if topo["bbox"] else None,
        "bbox_xlen": round(topo["bbox"]["xlen"], 6) if topo["bbox"] else None,
        "bbox_ylen": round(topo["bbox"]["ylen"], 6) if topo["bbox"] else None,
        "bbox_zlen": round(topo["bbox"]["zlen"], 6) if topo["bbox"] else None,
    })

    rep_stats = {}
    for rep in representations:
        encode_model, sequence_stats = _codec(rep)
        seq = encode_model(data, q=q)
        if not seq:
            rep_stats[rep] = {"encode_ok": False}
            rec[f"{rep}_encode_ok"] = False
            continue
        stats = sequence_stats(seq)
        rep_stats[rep] = {"encode_ok": True, **stats}
        rec[f"{rep}_encode_ok"] = True
        for key, value in stats.items():
            if isinstance(value, (int, float, bool)):
                rec[f"{rep}_{key}"] = value

    main_rep = "v2" if "v2" in rep_stats and rep_stats["v2"].get("encode_ok") else representations[0]
    rec["difficulty"] = difficulty_from_stats(topo, rep_stats.get(main_rep, {}))
    return rec


def build_summary(records: list[dict[str, Any]], q: int,
                  representations: list[str]) -> dict[str, Any]:
    ok = [r for r in records if "error" not in r]
    projects = Counter(r["project_id"] for r in ok)
    difficulty = Counter(r.get("difficulty", "unknown") for r in ok)
    summary: dict[str, Any] = {
        "total_json": len(records),
        "ok_json": len(ok),
        "failed_json": len(records) - len(ok),
        "q_bits": q,
        "quant_step_mm": round(16000.0 / ((2 ** q) - 1), 6),
        "with_image": sum(1 for r in ok if r.get("has_image")),
        "missing_image": sum(1 for r in ok if not r.get("has_image")),
        "n_projects": len(projects),
        "project_sample_count": dict(sorted(projects.items())),
        "difficulty_distribution": dict(sorted(difficulty.items())),
        "topology": {
            "faces": _dist([r.get("n_faces") for r in ok]),
            "global_edges": _dist([r.get("n_global_edges") for r in ok]),
            "vertices": _dist([r.get("n_vertices") for r in ok]),
            "loop_refs": _dist([r.get("n_loop_refs") for r in ok]),
            "arcs": _dist([r.get("n_arcs") for r in ok]),
            "arc_ratio": _dist([r.get("arc_ratio") for r in ok]),
            "degenerate_edges_q": _dist([r.get("n_degenerate_edges_q") for r in ok]),
        },
        "bbox": {
            "diag": _dist([r.get("bbox_diag") for r in ok]),
            "xlen": _dist([r.get("bbox_xlen") for r in ok]),
            "ylen": _dist([r.get("bbox_ylen") for r in ok]),
            "zlen": _dist([r.get("bbox_zlen") for r in ok]),
        },
        "representations": {},
    }

    for rep in representations:
        rep_ok = [r for r in ok if r.get(f"{rep}_encode_ok")]
        summary["representations"][rep] = {
            "encode_ok": len(rep_ok),
            "encode_fail": len(ok) - len(rep_ok),
            "tokens": _dist([r.get(f"{rep}_n_tokens") for r in rep_ok]),
            "faces": _dist([r.get(f"{rep}_n_faces") for r in rep_ok]),
            "edges": _dist([r.get(f"{rep}_n_edges") for r in rep_ok]),
            "vertices": _dist([r.get(f"{rep}_n_vertices") for r in rep_ok]),
            "loop_refs": _dist([r.get(f"{rep}_n_loop_refs") for r in rep_ok]),
        }
    if "v1" in representations and "v2" in representations:
        pairs = [
            r for r in ok
            if r.get("v1_n_tokens") is not None and r.get("v2_n_tokens") is not None
        ]
        summary["v2_vs_v1"] = {
            "paired_samples": len(pairs),
            "token_delta_v2_minus_v1": _dist([
                r.get("v2_n_tokens") - r.get("v1_n_tokens") for r in pairs
            ]),
            "token_ratio_v2_over_v1": _dist([
                r.get("v2_n_tokens") / max(1, r.get("v1_n_tokens")) for r in pairs
            ]),
        }
    return summary


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    keys = sorted({k for row in rows for k in row if not isinstance(row.get(k), (dict, list))})
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows({k: row.get(k) for k in keys} for row in rows)


def main() -> int:
    parser = argparse.ArgumentParser(description="Compute benchmark dataset statistics.")
    parser.add_argument("--json_root", required=True)
    parser.add_argument("--img_root", default=None)
    parser.add_argument("--q", type=int, default=14)
    parser.add_argument("--representations", nargs="+", choices=["v1", "v2"], default=["v1", "v2"])
    parser.add_argument("--limit_subdirs", nargs="*", default=None)
    parser.add_argument("--output", default="dataset_stats.json")
    parser.add_argument("--csv", default=None)
    args = parser.parse_args()

    _ensure_train_on_path()

    json_root = Path(args.json_root)
    img_root = Path(args.img_root) if args.img_root else None
    limit_subdirs = set(args.limit_subdirs) if args.limit_subdirs else None
    files = list(_iter_json_files(json_root, limit_subdirs=limit_subdirs))
    records = [
        evaluate_sample(path, subdir, img_root, q=args.q, representations=args.representations)
        for path, subdir in files
    ]
    report = {
        "summary": build_summary(records, q=args.q, representations=args.representations),
        "details": records,
    }

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with open(output, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    if args.csv:
        write_csv(Path(args.csv), records)

    print(json.dumps(report["summary"], ensure_ascii=False, indent=2))
    print(f"Output: {output}")
    if args.csv:
        print(f"CSV: {args.csv}")
    return 0 if report["summary"]["failed_json"] == 0 else 1


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
