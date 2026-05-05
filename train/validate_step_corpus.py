#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Validate a corpus of STEP files.

Input can be a canonical GT manifest from generate_canonical_gt.py or a STEP
root. The validator reports OCC/cadquery readability, shape validity, free
edges, topology counts, and bbox distributions without doing pairwise Chamfer.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def _ensure_train_on_path() -> None:
    script_dir = Path(__file__).resolve().parent
    if str(script_dir) not in sys.path:
        sys.path.insert(0, str(script_dir))


def _iter_manifest_steps(manifest: Path):
    with open(manifest, "r", encoding="utf-8") as f:
        data = json.load(f)
    for rec in data.get("details", []):
        if rec.get("status") not in ("ok", "skip_exists"):
            continue
        step = rec.get("step")
        if step:
            yield {
                "id": _sample_id_from_step(Path(step)),
                "step": step,
                "json": rec.get("json"),
                "gt_step_source": rec.get("gt_step_source"),
            }


def _iter_root_steps(root: Path):
    for path in sorted(root.rglob("*.step")):
        yield {"id": _sample_id_from_step(path), "step": str(path)}


def _sample_id_from_step(path: Path) -> str:
    stem = path.stem
    if path.parent.name:
        return f"{path.parent.name}__{stem}"
    return stem


def _bbox_dict(shape) -> dict[str, float]:
    bb = shape.BoundingBox()
    return {
        "xmin": float(bb.xmin),
        "ymin": float(bb.ymin),
        "zmin": float(bb.zmin),
        "xmax": float(bb.xmax),
        "ymax": float(bb.ymax),
        "zmax": float(bb.zmax),
        "xlen": float(bb.xlen),
        "ylen": float(bb.ylen),
        "zlen": float(bb.zlen),
        "diag": float(math.sqrt(bb.xlen * bb.xlen + bb.ylen * bb.ylen + bb.zlen * bb.zlen)),
    }


def _free_edge_count(shape) -> int | None:
    try:
        from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
        from OCP.TopAbs import TopAbs_EDGE
        from OCP.TopExp import TopExp_Explorer

        fb = ShapeAnalysis_FreeBounds(shape.wrapped, 1.0)
        exp = TopExp_Explorer(fb.GetOpenWires(), TopAbs_EDGE)
        count = 0
        while exp.More():
            count += 1
            exp.Next()
        return count
    except Exception:
        return None


def validate_step(rec: dict[str, Any]) -> dict[str, Any]:
    import cadquery as cq

    out = dict(rec)
    step = Path(rec["step"])
    out["exists"] = step.exists()
    if not step.exists():
        out["occ_read_ok"] = False
        out["error"] = "missing_step"
        return out

    try:
        imported = cq.importers.importStep(str(step))
        shape = imported.val() if hasattr(imported, "val") else imported
        out["occ_read_ok"] = True
        try:
            out["shape_valid"] = bool(shape.isValid())
        except Exception:
            out["shape_valid"] = None
        out["n_solids"] = len(shape.Solids())
        out["n_shells"] = len(shape.Shells())
        out["n_faces"] = len(shape.Faces())
        out["n_edges"] = len(shape.Edges())
        out["n_vertices"] = len(shape.Vertices())
        out["free_edges"] = _free_edge_count(shape)
        out.update({f"bbox_{k}": v for k, v in _bbox_dict(shape).items()})
    except Exception as exc:
        out["occ_read_ok"] = False
        out["shape_valid"] = False
        out["error"] = str(exc)
    return out


def _avg(values: list[Any]) -> float | None:
    vals = [float(v) for v in values if v is not None]
    return round(sum(vals) / len(vals), 6) if vals else None


def _percentile(values: list[Any], p: float) -> float | None:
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


def _dist(values: list[Any]) -> dict[str, Any]:
    vals = [float(v) for v in values if v is not None and math.isfinite(float(v))]
    if not vals:
        return {"count": 0}
    return {
        "count": len(vals),
        "min": round(min(vals), 6),
        "mean": round(sum(vals) / len(vals), 6),
        "median": _percentile(vals, 50),
        "p95": _percentile(vals, 95),
        "max": round(max(vals), 6),
    }


def summarize(records: list[dict[str, Any]], duration_sec: float) -> dict[str, Any]:
    total = len(records)
    read_ok = [r for r in records if r.get("occ_read_ok")]
    return {
        "total": total,
        "occ_read_ok": len(read_ok),
        "occ_read_rate": round(len(read_ok) / total, 6) if total else 0,
        "shape_valid_count": sum(1 for r in read_ok if r.get("shape_valid") is True),
        "shape_valid_rate": round(sum(1 for r in read_ok if r.get("shape_valid") is True) / total, 6) if total else 0,
        "zero_free_edge_count": sum(1 for r in read_ok if r.get("free_edges") == 0),
        "zero_free_edge_rate": round(sum(1 for r in read_ok if r.get("free_edges") == 0) / total, 6) if total else 0,
        "avg_free_edges": _avg([r.get("free_edges") for r in read_ok]),
        "faces": _dist([r.get("n_faces") for r in read_ok]),
        "edges": _dist([r.get("n_edges") for r in read_ok]),
        "vertices": _dist([r.get("n_vertices") for r in read_ok]),
        "bbox_diag": _dist([r.get("bbox_diag") for r in read_ok]),
        "duration_sec": round(duration_sec, 2),
    }


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    keys = sorted({k for row in rows for k in row})
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate STEP corpus.")
    parser.add_argument("--manifest", default=None)
    parser.add_argument("--step_root", default=None)
    parser.add_argument("--output", default="step_corpus_validation.json")
    parser.add_argument("--csv", default=None)
    args = parser.parse_args()

    _ensure_train_on_path()
    if not args.manifest and not args.step_root:
        parser.error("Use --manifest or --step_root")

    items = list(_iter_manifest_steps(Path(args.manifest))) if args.manifest else list(_iter_root_steps(Path(args.step_root)))
    start = time.time()
    records = []
    for idx, rec in enumerate(items, start=1):
        if idx == 1 or idx % 100 == 0 or idx == len(items):
            print(f"[{idx}/{len(items)}] {rec['step']}")
        records.append(validate_step(rec))

    report = {
        "summary": summarize(records, time.time() - start),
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
    return 0 if report["summary"]["occ_read_ok"] == report["summary"]["total"] else 1


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
