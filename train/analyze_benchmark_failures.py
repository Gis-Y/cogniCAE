#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Failure-case analyzer for CAD benchmark reports.

It consumes cad_benchmark.py JSON outputs and produces a compact table of
invalid samples, high-distance outliers, bbox explosions, and CAD-kernel
topology changes. This is meant for paper failure analysis and for deciding
which cases need repair-module work.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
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


def _load_report(path: Path) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if "details" not in data:
        raise ValueError(f"Missing details in benchmark report: {path}")
    return data


def _infer_label(path: Path, fallback: str | None = None) -> str:
    if fallback:
        return fallback
    name = path.stem
    for token in name.split("_"):
        if token.startswith("q") and token[1:].isdigit():
            return token
    return name


def _max_abs_bbox_error(rec: dict[str, Any]) -> float:
    bbox = rec.get("diff", {}).get("bbox_span_error", {})
    return max((_safe_float(v) for v in bbox.values()), key=abs, default=0.0)


def classify_failure(rec: dict[str, Any], hausdorff_threshold: float,
                     chamfer_threshold: float, bbox_threshold: float) -> str:
    if "error" in rec:
        return "read_or_eval_error"

    diff = rec.get("diff", {})
    geom = rec.get("geometry", {})
    chamfer = _safe_float(geom.get("chamfer_mean_mm"))
    hausdorff = _safe_float(geom.get("hausdorff_mm"))
    pred_to_gt = _safe_float(geom.get("pred_to_gt_mean_mm"))
    gt_to_pred = _safe_float(geom.get("gt_to_pred_mean_mm"))
    max_bbox_err = abs(_max_abs_bbox_error(rec))

    if diff.get("both_shape_valid") is not True:
        free_edge_error = diff.get("free_edge_error")
        if free_edge_error not in (None, 0):
            return "invalid_shape_with_free_edges"
        return "invalid_shape"

    if max_bbox_err >= bbox_threshold:
        if pred_to_gt > max(5.0 * gt_to_pred, gt_to_pred + 10.0):
            return "bbox_explosion_pred_overshoot"
        return "bbox_explosion"

    count_changed = any(
        diff.get(key, 0) != 0
        for key in ("face_count_error", "edge_count_error", "vertex_count_error")
    )
    if count_changed and chamfer <= chamfer_threshold and hausdorff >= hausdorff_threshold:
        return "kernel_topology_change_local_outlier"

    if hausdorff >= hausdorff_threshold and chamfer <= chamfer_threshold:
        return "local_hausdorff_outlier"

    if chamfer >= chamfer_threshold:
        return "global_geometry_error"

    if count_changed:
        return "kernel_topology_count_change"

    return "minor_or_ok"


def record_row(report_label: str, rec: dict[str, Any],
               hausdorff_threshold: float, chamfer_threshold: float,
               bbox_threshold: float) -> dict[str, Any]:
    diff = rec.get("diff", {})
    geom = rec.get("geometry", {})
    gt = rec.get("gt", {})
    pred = rec.get("pred", {})
    row = {
        "report": report_label,
        "id": rec.get("id"),
        "category": classify_failure(
            rec,
            hausdorff_threshold=hausdorff_threshold,
            chamfer_threshold=chamfer_threshold,
            bbox_threshold=bbox_threshold,
        ),
        "shape_valid": diff.get("both_shape_valid"),
        "free_edge_error": diff.get("free_edge_error"),
        "face_count_error": diff.get("face_count_error"),
        "edge_count_error": diff.get("edge_count_error"),
        "vertex_count_error": diff.get("vertex_count_error"),
        "max_abs_bbox_span_error_mm": round(abs(_max_abs_bbox_error(rec)), 6),
        "bbox_xlen_error": diff.get("bbox_span_error", {}).get("xlen"),
        "bbox_ylen_error": diff.get("bbox_span_error", {}).get("ylen"),
        "bbox_zlen_error": diff.get("bbox_span_error", {}).get("zlen"),
        "chamfer_mean_mm": geom.get("chamfer_mean_mm"),
        "hausdorff_mm": geom.get("hausdorff_mm"),
        "pred_to_gt_mean_mm": geom.get("pred_to_gt_mean_mm"),
        "gt_to_pred_mean_mm": geom.get("gt_to_pred_mean_mm"),
        "gt_faces": gt.get("n_faces"),
        "pred_faces": pred.get("n_faces"),
        "gt_edges": gt.get("n_edges"),
        "pred_edges": pred.get("n_edges"),
        "gt_vertices": gt.get("n_vertices"),
        "pred_vertices": pred.get("n_vertices"),
        "gt_step": rec.get("gt_step"),
        "pred_step": rec.get("pred_step"),
    }
    return row


def should_report(row: dict[str, Any], hausdorff_threshold: float,
                  chamfer_threshold: float) -> bool:
    if row["category"] != "minor_or_ok":
        return True
    if row.get("shape_valid") is not True:
        return True
    if abs(_safe_float(row.get("hausdorff_mm"))) >= hausdorff_threshold:
        return True
    if abs(_safe_float(row.get("chamfer_mean_mm"))) >= chamfer_threshold:
        return True
    return False


def summarize(rows: list[dict[str, Any]], total_by_report: dict[str, int]) -> list[dict[str, Any]]:
    summaries = []
    for report in sorted(total_by_report):
        subset = [r for r in rows if r["report"] == report]
        category_counts: dict[str, int] = {}
        for row in subset:
            category_counts[row["category"]] = category_counts.get(row["category"], 0) + 1
        summaries.append({
            "report": report,
            "total_samples": total_by_report[report],
            "reported_failures_or_outliers": len(subset),
            "category_counts": category_counts,
        })
    return summaries


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    keys = sorted({k for row in rows for k in row})
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze CAD benchmark failure cases.")
    parser.add_argument("--reports", nargs="+", required=True)
    parser.add_argument("--labels", nargs="*", default=None)
    parser.add_argument("--hausdorff_threshold", type=float, default=5.0)
    parser.add_argument("--chamfer_threshold", type=float, default=1.0)
    parser.add_argument("--bbox_threshold", type=float, default=20.0)
    parser.add_argument("--top_k", type=int, default=10)
    parser.add_argument("--output", default="failure_analysis.json")
    parser.add_argument("--csv", default=None)
    args = parser.parse_args()

    labels = args.labels or []
    rows: list[dict[str, Any]] = []
    total_by_report: dict[str, int] = {}

    for idx, report_arg in enumerate(args.reports):
        report_path = Path(report_arg)
        label = _infer_label(report_path, labels[idx] if idx < len(labels) else None)
        report = _load_report(report_path)
        details = report["details"]
        total_by_report[label] = len(details)
        candidates = [
            record_row(
                label,
                rec,
                hausdorff_threshold=args.hausdorff_threshold,
                chamfer_threshold=args.chamfer_threshold,
                bbox_threshold=args.bbox_threshold,
            )
            for rec in details
        ]
        reported = [
            row for row in candidates
            if should_report(row, args.hausdorff_threshold, args.chamfer_threshold)
        ]
        reported = sorted(
            reported,
            key=lambda r: (
                _safe_float(r.get("hausdorff_mm")),
                _safe_float(r.get("chamfer_mean_mm")),
                _safe_float(r.get("max_abs_bbox_span_error_mm")),
            ),
            reverse=True,
        )
        rows.extend(reported[:args.top_k])

    result = {
        "settings": {
            "hausdorff_threshold": args.hausdorff_threshold,
            "chamfer_threshold": args.chamfer_threshold,
            "bbox_threshold": args.bbox_threshold,
            "top_k_per_report": args.top_k,
        },
        "summary": summarize(rows, total_by_report),
        "failures": rows,
    }

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with open(output, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
    if args.csv:
        write_csv(Path(args.csv), rows)

    print(json.dumps(result["summary"], ensure_ascii=False, indent=2))
    print(f"Output: {output}")
    if args.csv:
        print(f"CSV: {args.csv}")
    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
