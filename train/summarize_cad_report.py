#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Summarize CAD benchmark reports with robust statistics.

The primary cad_benchmark.py summary keeps the headline averages. This helper
adds median / P95 / max values and a compact worst-case table, which is easier
to use in paper tables and failure analysis.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path
from typing import Any

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def _safe_float(value: Any, default: float = 0.0) -> float:
    try:
        if value is None:
            return default
        out = float(value)
        if not math.isfinite(out):
            return default
        return out
    except Exception:
        return default


def _quantile(values: list[float], q: float) -> float:
    if not values:
        return 0.0
    xs = sorted(values)
    if len(xs) == 1:
        return xs[0]
    pos = (len(xs) - 1) * q
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return xs[lo]
    frac = pos - lo
    return xs[lo] * (1.0 - frac) + xs[hi] * frac


def _mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def _round(value: float) -> float:
    return round(float(value), 6)


def _bbox_max_abs(rec: dict[str, Any]) -> float:
    bbox = rec.get("diff", {}).get("bbox_span_error", {})
    values = [_safe_float(v) for v in bbox.values()]
    return max((abs(v) for v in values), default=0.0)


def _maybe_float(value: Any) -> float | None:
    if value is None:
        return None
    try:
        out = float(value)
        return out if math.isfinite(out) else None
    except Exception:
        return None


def _metric_block(values: list[float | None]) -> dict[str, float | int | None]:
    values = [v for v in values if v is not None and math.isfinite(float(v))]
    if not values:
        return {
            "count": 0,
            "mean": None,
            "median": None,
            "p95": None,
            "max": None,
        }
    return {
        "count": len(values),
        "mean": _round(_mean(values)),
        "median": _round(_quantile(values, 0.50)),
        "p95": _round(_quantile(values, 0.95)),
        "max": _round(max(values) if values else 0.0),
    }


def _ids_from_split_json(path: Path) -> set[str]:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, list):
        raise ValueError(f"Split JSON must contain a list: {path}")
    return {str(item["id"]) for item in data}


def _summarize_rows(label: str, rows: list[dict[str, Any]]) -> dict[str, Any]:
    chamfers = [r["chamfer_mean_mm"] for r in rows]
    hausdorffs = [r["hausdorff_mm"] for r in rows]
    bbox_errors = [r["max_abs_bbox_span_error_mm"] for r in rows]
    face_errors = [abs(_safe_float(r["face_count_error"])) for r in rows]
    edge_errors = [abs(_safe_float(r["edge_count_error"])) for r in rows]
    vertex_errors = [abs(_safe_float(r["vertex_count_error"])) for r in rows]

    total = len(rows)
    shape_invalid = [r for r in rows if not r["both_shape_valid"]]
    count_changed = [
        r for r in rows
        if any(_safe_float(r[k]) != 0.0 for k in (
            "face_count_error", "edge_count_error", "vertex_count_error"
        ))
    ]

    return {
        "label": label,
        "total": total,
        "occ_read_rate": _round(sum(1 for r in rows if r["both_occ_read_ok"]) / total) if total else 0.0,
        "shape_valid_rate": _round(sum(1 for r in rows if r["both_shape_valid"]) / total) if total else 0.0,
        "shape_invalid_count": len(shape_invalid),
        "topology_count_changed_count": len(count_changed),
        "topology_count_changed_rate": _round(len(count_changed) / total) if total else 0.0,
        "chamfer_mean_mm": _metric_block(chamfers),
        "hausdorff_mm": _metric_block(hausdorffs),
        "bbox_max_abs_span_error_mm": _metric_block(bbox_errors),
        "abs_face_count_error": _metric_block(face_errors),
        "abs_edge_count_error": _metric_block(edge_errors),
        "abs_vertex_count_error": _metric_block(vertex_errors),
    }


def summarize_report(path: Path, label: str | None, top_k: int) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        report = json.load(f)

    details = report.get("details", [])
    if not isinstance(details, list):
        raise ValueError(f"Missing details list in {path}")

    rows: list[dict[str, Any]] = []
    for rec in details:
        geom = rec.get("geometry", {})
        diff = rec.get("diff", {})
        pred = rec.get("pred", {})
        rows.append({
            "id": rec.get("id"),
            "both_occ_read_ok": bool(diff.get("both_occ_read_ok")),
            "both_shape_valid": bool(diff.get("both_shape_valid")),
            "pred_free_edges": pred.get("free_edges"),
            "free_edge_error": diff.get("free_edge_error"),
            "face_count_error": diff.get("face_count_error"),
            "edge_count_error": diff.get("edge_count_error"),
            "vertex_count_error": diff.get("vertex_count_error"),
            "chamfer_mean_mm": _maybe_float(geom.get("chamfer_mean_mm")),
            "hausdorff_mm": _maybe_float(geom.get("hausdorff_mm")),
            "pred_to_gt_mean_mm": _maybe_float(geom.get("pred_to_gt_mean_mm")),
            "gt_to_pred_mean_mm": _maybe_float(geom.get("gt_to_pred_mean_mm")),
            "max_abs_bbox_span_error_mm": _bbox_max_abs(rec),
            "gt_step": rec.get("gt_step"),
            "pred_step": rec.get("pred_step"),
        })

    worst_hausdorff = sorted(
        [r for r in rows if r["hausdorff_mm"] is not None],
        key=lambda r: r["hausdorff_mm"],
        reverse=True,
    )[:top_k]
    worst_chamfer = sorted(
        [r for r in rows if r["chamfer_mean_mm"] is not None],
        key=lambda r: r["chamfer_mean_mm"],
        reverse=True,
    )[:top_k]

    return {
        "label": label or path.stem,
        "source_report": str(path),
        "headline": report.get("summary", {}),
        "robust": _summarize_rows(label or path.stem, rows),
        "_rows": rows,
        "worst_hausdorff": worst_hausdorff,
        "worst_chamfer": worst_chamfer,
    }


def _write_csv(path: Path, summaries: list[dict[str, Any]]) -> None:
    fields = [
        "label", "total", "occ_read_rate", "shape_valid_rate",
        "shape_invalid_count", "topology_count_changed_count",
        "topology_count_changed_rate", "chamfer_mean", "chamfer_median",
        "chamfer_p95", "chamfer_max", "hausdorff_mean", "hausdorff_median",
        "hausdorff_p95", "hausdorff_max", "bbox_error_mean",
        "bbox_error_p95", "bbox_error_max", "face_error_mean",
        "edge_error_mean", "vertex_error_mean",
    ]
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for item in summaries:
            r = item["robust"] if "robust" in item else item
            writer.writerow({
                "label": item["label"],
                "total": r["total"],
                "occ_read_rate": r["occ_read_rate"],
                "shape_valid_rate": r["shape_valid_rate"],
                "shape_invalid_count": r["shape_invalid_count"],
                "topology_count_changed_count": r["topology_count_changed_count"],
                "topology_count_changed_rate": r["topology_count_changed_rate"],
                "chamfer_mean": r["chamfer_mean_mm"]["mean"],
                "chamfer_median": r["chamfer_mean_mm"]["median"],
                "chamfer_p95": r["chamfer_mean_mm"]["p95"],
                "chamfer_max": r["chamfer_mean_mm"]["max"],
                "hausdorff_mean": r["hausdorff_mm"]["mean"],
                "hausdorff_median": r["hausdorff_mm"]["median"],
                "hausdorff_p95": r["hausdorff_mm"]["p95"],
                "hausdorff_max": r["hausdorff_mm"]["max"],
                "bbox_error_mean": r["bbox_max_abs_span_error_mm"]["mean"],
                "bbox_error_p95": r["bbox_max_abs_span_error_mm"]["p95"],
                "bbox_error_max": r["bbox_max_abs_span_error_mm"]["max"],
                "face_error_mean": r["abs_face_count_error"]["mean"],
                "edge_error_mean": r["abs_edge_count_error"]["mean"],
                "vertex_error_mean": r["abs_vertex_count_error"]["mean"],
            })


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reports", nargs="+", required=True, help="CAD benchmark JSON reports.")
    parser.add_argument("--labels", nargs="*", default=None, help="Optional labels aligned with --reports.")
    parser.add_argument("--top_k", type=int, default=20)
    parser.add_argument("--split_jsons", nargs="*", default=None, help="Optional split JSON files for grouped summaries.")
    parser.add_argument("--split_labels", nargs="*", default=None, help="Optional labels aligned with --split_jsons.")
    parser.add_argument("--output", required=True, help="Output summary JSON.")
    parser.add_argument("--csv", default=None, help="Optional output summary CSV.")
    args = parser.parse_args()

    labels = args.labels or []
    summaries = []
    for i, report in enumerate(args.reports):
        label = labels[i] if i < len(labels) else None
        summaries.append(summarize_report(Path(report), label, args.top_k))

    split_summaries = []
    split_jsons = args.split_jsons or []
    split_labels = args.split_labels or []
    if split_jsons:
        if len(summaries) != 1:
            raise ValueError("--split_jsons currently supports exactly one report.")
        by_id = {str(row["id"]): row for row in summaries[0]["_rows"]}
        for i, split_json in enumerate(split_jsons):
            split_label = split_labels[i] if i < len(split_labels) else Path(split_json).stem
            ids = _ids_from_split_json(Path(split_json))
            rows = [by_id[sid] for sid in sorted(ids) if sid in by_id]
            split_summaries.append(_summarize_rows(split_label, rows))

    for summary in summaries:
        summary.pop("_rows", None)

    output = {"summaries": summaries, "split_summaries": split_summaries}
    with open(args.output, "w", encoding="utf-8") as f:
        json.dump(output, f, ensure_ascii=False, indent=2)
    if args.csv:
        _write_csv(Path(args.csv), summaries + split_summaries)

    print(json.dumps(output, ensure_ascii=False, indent=2))
    print(f"Output: {args.output}")
    if args.csv:
        print(f"CSV: {args.csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
