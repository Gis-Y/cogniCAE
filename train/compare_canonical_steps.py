#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Compare a predicted STEP file against canonical GT STEP.

This is a lightweight smoke benchmark for the normalized-coordinate workflow.
Use the canonical STEP regenerated from JSON, not the original raw STP.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def _read_step(path: Path):
    import cadquery as cq

    result = cq.importers.importStep(str(path))
    if hasattr(result, "val"):
        return result.val()
    return result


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


def _bbox(shape):
    bb = shape.BoundingBox()
    return {
        "xmin": bb.xmin,
        "ymin": bb.ymin,
        "zmin": bb.zmin,
        "xmax": bb.xmax,
        "ymax": bb.ymax,
        "zmax": bb.zmax,
        "xlen": bb.xlen,
        "ylen": bb.ylen,
        "zlen": bb.zlen,
    }


def _shape_info(path: Path):
    shape = _read_step(path)
    valid = None
    try:
        valid = bool(shape.isValid())
    except Exception:
        pass
    return {
        "path": str(path),
        "occ_read_ok": True,
        "shape_valid": valid,
        "n_solids": len(shape.Solids()),
        "n_shells": len(shape.Shells()),
        "n_faces": len(shape.Faces()),
        "n_edges": len(shape.Edges()),
        "n_vertices": len(shape.Vertices()),
        "free_edges": _free_edge_count(shape),
        "bbox": _bbox(shape),
    }


def _diff(pred: dict, gt: dict):
    bbox_diff = {
        key: round(pred["bbox"][key] - gt["bbox"][key], 6)
        for key in ("xlen", "ylen", "zlen")
    }
    return {
        "face_count_error": pred["n_faces"] - gt["n_faces"],
        "edge_count_error": pred["n_edges"] - gt["n_edges"],
        "vertex_count_error": pred["n_vertices"] - gt["n_vertices"],
        "bbox_span_error": bbox_diff,
        "both_occ_read_ok": pred["occ_read_ok"] and gt["occ_read_ok"],
        "both_shape_valid": pred["shape_valid"] is True and gt["shape_valid"] is True,
        "gt_step_source": "canonical_from_normalized_json",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare predicted STEP with canonical GT STEP.")
    parser.add_argument("--gt", required=True, help="Canonical GT STEP regenerated from normalized JSON.")
    parser.add_argument("--pred", required=True, help="Predicted or roundtrip STEP.")
    parser.add_argument("--report", default=None, help="Optional JSON report path.")
    args = parser.parse_args()

    gt_path = Path(args.gt)
    pred_path = Path(args.pred)
    try:
        gt = _shape_info(gt_path)
        pred = _shape_info(pred_path)
        report = {"gt": gt, "pred": pred, "diff": _diff(pred, gt)}
    except Exception as exc:
        report = {
            "gt": {"path": str(gt_path)},
            "pred": {"path": str(pred_path)},
            "error": str(exc),
            "gt_step_source": "canonical_from_normalized_json",
        }

    print(json.dumps(report, ensure_ascii=False, indent=2))
    if args.report:
        out = Path(args.report)
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
    return 0 if "error" not in report else 1


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
