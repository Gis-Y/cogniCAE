#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Strict CAD benchmark for canonical GT STEP vs predicted STEP.

Important:
  GT STEP should be regenerated from normalized JSON. Do not compare model
  predictions directly with the original raw STP files if those were centered
  or scaled during STEP->JSON conversion.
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

import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


GT_STEP_SOURCE = "canonical_from_normalized_json"


def sample_id_to_step_path(root: Path, sample_id: str, suffix: str = "") -> Path:
    if "__" in sample_id:
        folder, stem = sample_id.split("__", 1)
        nested = root / folder / f"{stem}{suffix}.step"
        if nested.exists():
            return nested
        return root / f"{stem}{suffix}.step"
    return root / f"{sample_id}{suffix}.step"


def read_step_shape(path: Path):
    import cadquery as cq

    result = cq.importers.importStep(str(path))
    if hasattr(result, "val"):
        return result.val()
    return result


def free_edge_count(shape) -> int | None:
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


def bbox_dict(shape) -> dict[str, float]:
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
    }


def shape_info_from_shape(path: Path, shape) -> dict[str, Any]:
    try:
        shape_valid = bool(shape.isValid())
    except Exception:
        shape_valid = None
    return {
        "path": str(path),
        "occ_read_ok": True,
        "shape_valid": shape_valid,
        "n_solids": len(shape.Solids()),
        "n_shells": len(shape.Shells()),
        "n_faces": len(shape.Faces()),
        "n_edges": len(shape.Edges()),
        "n_vertices": len(shape.Vertices()),
        "free_edges": free_edge_count(shape),
        "bbox": bbox_dict(shape),
    }


def shape_info(path: Path) -> dict[str, Any]:
    return shape_info_from_shape(path, read_step_shape(path))


def _vectors_to_array(vertices: list[Any]) -> np.ndarray:
    pts = []
    for v in vertices:
        pts.append([float(v.x), float(v.y), float(v.z)])
    return np.asarray(pts, dtype=np.float64)


def tessellate_shape_mesh(shape, tolerance: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    vertices, triangles = shape.tessellate(tolerance)
    pts = _vectors_to_array(vertices)
    if len(pts) == 0:
        return np.zeros((0, 3), dtype=np.float64), np.zeros((0, 3), dtype=np.int64)
    if not triangles:
        return pts, np.zeros((0, 3), dtype=np.int64)

    tri = np.asarray(triangles, dtype=np.int64)
    a, b, c = pts[tri[:, 0]], pts[tri[:, 1]], pts[tri[:, 2]]
    areas = np.linalg.norm(np.cross(b - a, c - a), axis=1) * 0.5
    valid = areas > 1e-12
    if not np.any(valid):
        return pts, np.zeros((0, 3), dtype=np.int64)
    return pts, tri[valid]


def sample_mesh_points(pts: np.ndarray, tri: np.ndarray, n_points: int = 4096,
                       seed: int = 42) -> np.ndarray:
    if len(pts) == 0:
        return np.zeros((0, 3), dtype=np.float64)
    if len(tri) == 0:
        return pts
    a, b, c = pts[tri[:, 0]], pts[tri[:, 1]], pts[tri[:, 2]]
    areas = np.linalg.norm(np.cross(b - a, c - a), axis=1) * 0.5
    valid = areas > 1e-12
    if not np.any(valid):
        return pts
    tri = tri[valid]
    areas = areas[valid]
    probs = areas / areas.sum()

    rng = np.random.default_rng(seed)
    chosen = rng.choice(len(tri), size=n_points, replace=True, p=probs)
    tri_pts = pts[tri[chosen]]

    u = rng.random(n_points)
    v = rng.random(n_points)
    flip = u + v > 1.0
    u[flip] = 1.0 - u[flip]
    v[flip] = 1.0 - v[flip]
    return tri_pts[:, 0] + u[:, None] * (tri_pts[:, 1] - tri_pts[:, 0]) + v[:, None] * (tri_pts[:, 2] - tri_pts[:, 0])


def sample_shape_points(shape, n_points: int = 4096, tolerance: float = 1.0,
                        seed: int = 42) -> np.ndarray:
    pts, tri = tessellate_shape_mesh(shape, tolerance=tolerance)
    return sample_mesh_points(pts, tri, n_points=n_points, seed=seed)


def _point_triangle_distance2_block(points: np.ndarray, triangles: np.ndarray) -> np.ndarray:
    p = points[:, None, :]
    a = triangles[None, :, 0, :]
    b = triangles[None, :, 1, :]
    c = triangles[None, :, 2, :]

    ab = b - a
    ac = c - a
    ap = p - a
    d1 = np.sum(ab * ap, axis=2)
    d2 = np.sum(ac * ap, axis=2)

    bp = p - b
    d3 = np.sum(ab * bp, axis=2)
    d4 = np.sum(ac * bp, axis=2)

    cp = p - c
    d5 = np.sum(ab * cp, axis=2)
    d6 = np.sum(ac * cp, axis=2)

    dist2 = np.full(d1.shape, np.inf, dtype=np.float64)

    mask = (d1 <= 0.0) & (d2 <= 0.0)
    dist2 = np.where(mask, np.sum(ap * ap, axis=2), dist2)

    mask = (d3 >= 0.0) & (d4 <= d3)
    dist2 = np.where(mask, np.sum(bp * bp, axis=2), dist2)

    vc = d1 * d4 - d3 * d2
    mask = (vc <= 0.0) & (d1 >= 0.0) & (d3 <= 0.0)
    denom = np.where(np.abs(d1 - d3) > 1e-12, d1 - d3, 1.0)
    v = d1 / denom
    proj = a + v[:, :, None] * ab
    dist2 = np.where(mask, np.sum((p - proj) ** 2, axis=2), dist2)

    mask = (d6 >= 0.0) & (d5 <= d6)
    dist2 = np.where(mask, np.sum(cp * cp, axis=2), dist2)

    vb = d5 * d2 - d1 * d6
    mask = (vb <= 0.0) & (d2 >= 0.0) & (d6 <= 0.0)
    denom = np.where(np.abs(d2 - d6) > 1e-12, d2 - d6, 1.0)
    w = d2 / denom
    proj = a + w[:, :, None] * ac
    dist2 = np.where(mask, np.sum((p - proj) ** 2, axis=2), dist2)

    va = d3 * d6 - d5 * d4
    mask = (va <= 0.0) & ((d4 - d3) >= 0.0) & ((d5 - d6) >= 0.0)
    denom = np.where(np.abs((d4 - d3) + (d5 - d6)) > 1e-12,
                     (d4 - d3) + (d5 - d6), 1.0)
    w = (d4 - d3) / denom
    proj = b + w[:, :, None] * (c - b)
    dist2 = np.where(mask, np.sum((p - proj) ** 2, axis=2), dist2)

    denom = va + vb + vc
    denom = np.where(np.abs(denom) > 1e-12, denom, 1.0)
    v = vb / denom
    w = vc / denom
    proj = a + ab * v[:, :, None] + ac * w[:, :, None]
    face_dist2 = np.sum((p - proj) ** 2, axis=2)
    dist2 = np.where(np.isfinite(dist2), dist2, face_dist2)
    return dist2


def point_to_mesh_distances(points: np.ndarray, mesh_pts: np.ndarray, mesh_tri: np.ndarray,
                            point_chunk_size: int = 256,
                            triangle_chunk_size: int = 256) -> np.ndarray:
    if len(points) == 0 or len(mesh_pts) == 0:
        return np.asarray([], dtype=np.float64)
    if len(mesh_tri) == 0:
        return nearest_point_distances(points, mesh_pts)
    out = []
    mesh_triangles = mesh_pts[mesh_tri]
    for start in range(0, len(points), point_chunk_size):
        chunk = points[start:start + point_chunk_size]
        best = np.full(len(chunk), np.inf, dtype=np.float64)
        for tri_start in range(0, len(mesh_triangles), triangle_chunk_size):
            tri_chunk = mesh_triangles[tri_start:tri_start + triangle_chunk_size]
            dist2 = _point_triangle_distance2_block(chunk, tri_chunk)
            best = np.minimum(best, np.min(dist2, axis=1))
        out.append(np.sqrt(best))
    return np.concatenate(out)


def nearest_point_distances(src: np.ndarray, dst: np.ndarray, chunk_size: int = 512) -> np.ndarray:
    if len(src) == 0 or len(dst) == 0:
        return np.asarray([], dtype=np.float64)
    out = []
    for start in range(0, len(src), chunk_size):
        chunk = src[start:start + chunk_size]
        diff = chunk[:, None, :] - dst[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        out.append(np.sqrt(np.min(dist2, axis=1)))
    return np.concatenate(out)


def geometry_metrics(gt_shape, pred_shape, sample_points: int, tess_tol: float,
                     seed: int) -> dict[str, Any]:
    gt_mesh_pts, gt_mesh_tri = tessellate_shape_mesh(gt_shape, tolerance=tess_tol)
    pred_mesh_pts, pred_mesh_tri = tessellate_shape_mesh(pred_shape, tolerance=tess_tol)
    gt_pts = sample_mesh_points(gt_mesh_pts, gt_mesh_tri, n_points=sample_points, seed=seed)
    pred_pts = sample_mesh_points(pred_mesh_pts, pred_mesh_tri, n_points=sample_points, seed=seed + 1)
    pred_to_gt = point_to_mesh_distances(pred_pts, gt_mesh_pts, gt_mesh_tri)
    gt_to_pred = point_to_mesh_distances(gt_pts, pred_mesh_pts, pred_mesh_tri)
    both = np.concatenate([pred_to_gt, gt_to_pred])
    if len(both) == 0:
        return {
            "sample_points": sample_points,
            "tessellation_tolerance": tess_tol,
            "chamfer_mean_mm": None,
            "chamfer_rmse_mm": None,
            "hausdorff_mm": None,
        }
    return {
        "sample_points": sample_points,
        "tessellation_tolerance": tess_tol,
        "distance_mode": "sample_to_triangle_mesh",
        "gt_mesh_vertices": int(len(gt_mesh_pts)),
        "gt_mesh_triangles": int(len(gt_mesh_tri)),
        "pred_mesh_vertices": int(len(pred_mesh_pts)),
        "pred_mesh_triangles": int(len(pred_mesh_tri)),
        "pred_to_gt_mean_mm": round(float(np.mean(pred_to_gt)), 6),
        "gt_to_pred_mean_mm": round(float(np.mean(gt_to_pred)), 6),
        "chamfer_mean_mm": round(float(np.mean(both)), 6),
        "chamfer_rmse_mm": round(float(math.sqrt(np.mean(both * both))), 6),
        "hausdorff_mm": round(float(np.max(both)), 6),
    }


def diff_metrics(gt_info: dict[str, Any], pred_info: dict[str, Any],
                 q_bits: int | None) -> dict[str, Any]:
    bbox_error = {
        key: round(pred_info["bbox"][key] - gt_info["bbox"][key], 6)
        for key in ("xlen", "ylen", "zlen")
    }
    quant_step = None
    if q_bits is not None:
        quant_step = 16000.0 / ((2 ** q_bits) - 1)
    return {
        "face_count_error": pred_info["n_faces"] - gt_info["n_faces"],
        "edge_count_error": pred_info["n_edges"] - gt_info["n_edges"],
        "vertex_count_error": pred_info["n_vertices"] - gt_info["n_vertices"],
        "bbox_span_error": bbox_error,
        "both_occ_read_ok": pred_info["occ_read_ok"] and gt_info["occ_read_ok"],
        "both_shape_valid": pred_info["shape_valid"] is True and gt_info["shape_valid"] is True,
        "free_edge_error": (
            pred_info["free_edges"] - gt_info["free_edges"]
            if pred_info["free_edges"] is not None and gt_info["free_edges"] is not None
            else None
        ),
        "quantization_step_mm": round(quant_step, 6) if quant_step else None,
        "gt_step_source": GT_STEP_SOURCE,
    }


def evaluate_pair(sample_id: str, gt_step: Path, pred_step: Path,
                  sample_points: int, tess_tol: float, q_bits: int | None,
                  seed: int) -> dict[str, Any]:
    rec: dict[str, Any] = {
        "id": sample_id,
        "gt_step": str(gt_step),
        "pred_step": str(pred_step),
        "gt_step_source": GT_STEP_SOURCE,
    }
    try:
        gt_shape = read_step_shape(gt_step)
        pred_shape = read_step_shape(pred_step)
        gt_info = shape_info_from_shape(gt_step, gt_shape)
        pred_info = shape_info_from_shape(pred_step, pred_shape)
        rec["gt"] = gt_info
        rec["pred"] = pred_info
        rec["diff"] = diff_metrics(gt_info, pred_info, q_bits=q_bits)
        if sample_points > 0:
            rec["geometry"] = geometry_metrics(
                gt_shape, pred_shape,
                sample_points=sample_points,
                tess_tol=tess_tol,
                seed=seed,
            )
        else:
            rec["geometry"] = {
                "sample_points": sample_points,
                "tessellation_tolerance": tess_tol,
                "distance_mode": "skipped",
                "chamfer_mean_mm": None,
                "chamfer_rmse_mm": None,
                "hausdorff_mm": None,
            }
    except Exception as exc:
        rec["error"] = str(exc)
    return rec


def _load_dataset_items(path: Path) -> list[dict[str, Any]]:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if isinstance(data, list):
        return data
    raise ValueError(f"Dataset JSON must contain a list: {path}")


def _avg(values: list[float | int | None]) -> float | None:
    vals = [float(v) for v in values if v is not None]
    return round(sum(vals) / len(vals), 6) if vals else None


def summarize(details: list[dict[str, Any]]) -> dict[str, Any]:
    ok = [d for d in details if "error" not in d]
    return {
        "total": len(details),
        "ok": len(ok),
        "failed": len(details) - len(ok),
        "occ_read_rate": round(sum(1 for d in ok if d["diff"]["both_occ_read_ok"]) / len(details), 6) if details else 0,
        "shape_valid_rate": round(sum(1 for d in ok if d["diff"]["both_shape_valid"]) / len(details), 6) if details else 0,
        "avg_chamfer_mean_mm": _avg([d.get("geometry", {}).get("chamfer_mean_mm") for d in ok]),
        "avg_hausdorff_mm": _avg([d.get("geometry", {}).get("hausdorff_mm") for d in ok]),
        "avg_abs_face_count_error": _avg([abs(d["diff"]["face_count_error"]) for d in ok]),
        "avg_abs_edge_count_error": _avg([abs(d["diff"]["edge_count_error"]) for d in ok]),
        "avg_abs_vertex_count_error": _avg([abs(d["diff"]["vertex_count_error"]) for d in ok]),
        "gt_step_source": GT_STEP_SOURCE,
    }


def flatten_record(rec: dict[str, Any]) -> dict[str, Any]:
    row = {
        "id": rec.get("id"),
        "gt_step": rec.get("gt_step"),
        "pred_step": rec.get("pred_step"),
        "error": rec.get("error"),
        "gt_step_source": rec.get("gt_step_source"),
    }
    if "gt" in rec and "pred" in rec and "diff" in rec:
        geom = rec.get("geometry", {})
        row.update({
            "gt_faces": rec["gt"]["n_faces"],
            "pred_faces": rec["pred"]["n_faces"],
            "gt_edges": rec["gt"]["n_edges"],
            "pred_edges": rec["pred"]["n_edges"],
            "gt_vertices": rec["gt"]["n_vertices"],
            "pred_vertices": rec["pred"]["n_vertices"],
            "gt_free_edges": rec["gt"]["free_edges"],
            "pred_free_edges": rec["pred"]["free_edges"],
            "shape_valid": rec["diff"]["both_shape_valid"],
            "face_count_error": rec["diff"]["face_count_error"],
            "edge_count_error": rec["diff"]["edge_count_error"],
            "vertex_count_error": rec["diff"]["vertex_count_error"],
            "bbox_xlen_error": rec["diff"]["bbox_span_error"]["xlen"],
            "bbox_ylen_error": rec["diff"]["bbox_span_error"]["ylen"],
            "bbox_zlen_error": rec["diff"]["bbox_span_error"]["zlen"],
            "chamfer_mean_mm": geom.get("chamfer_mean_mm"),
            "chamfer_rmse_mm": geom.get("chamfer_rmse_mm"),
            "hausdorff_mm": geom.get("hausdorff_mm"),
        })
    return row


def write_csv(path: Path, records: list[dict[str, Any]]) -> None:
    rows = [flatten_record(r) for r in records]
    keys = sorted({k for row in rows for k in row})
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def write_report(path: Path, details: list[dict[str, Any]], args: argparse.Namespace) -> dict[str, Any]:
    report = {
        "summary": summarize(details),
        "settings": {
            "sample_points": args.sample_points,
            "tessellation_tolerance": args.tess_tol,
            "q_bits": args.q,
            "gt_step_source": GT_STEP_SOURCE,
            "geometry_enabled": args.sample_points > 0,
        },
        "details": details,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="Strict CAD benchmark for canonical GT STEP.")
    parser.add_argument("--gt", default=None, help="Single canonical GT STEP path.")
    parser.add_argument("--pred", default=None, help="Single predicted STEP path.")
    parser.add_argument("--dataset_json", nargs="+", default=None, help="Dataset JSON(s) for batch mode.")
    parser.add_argument("--gt_step_dir", default=None, help="Canonical GT STEP root.")
    parser.add_argument("--pred_step_dir", default=None, help="Predicted STEP root.")
    parser.add_argument("--pred_suffix", default="", help="Suffix before .step for predicted files.")
    parser.add_argument("--sample_points", type=int, default=4096)
    parser.add_argument("--tess_tol", type=float, default=1.0)
    parser.add_argument("--q", type=int, default=14)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--report", default="benchmark_report.json")
    parser.add_argument("--csv", default=None)
    parser.add_argument(
        "--checkpoint_every",
        type=int,
        default=0,
        help="Write partial JSON/CSV every N batch samples. 0 disables checkpointing.",
    )
    args = parser.parse_args()

    details: list[dict[str, Any]] = []
    report_path = Path(args.report)
    if args.gt and args.pred:
        details.append(evaluate_pair(
            "single", Path(args.gt), Path(args.pred),
            sample_points=args.sample_points,
            tess_tol=args.tess_tol,
            q_bits=args.q,
            seed=args.seed,
        ))
    elif args.dataset_json and args.gt_step_dir and args.pred_step_dir:
        items = []
        for dataset_json in args.dataset_json:
            items.extend(_load_dataset_items(Path(dataset_json)))
        gt_root = Path(args.gt_step_dir)
        pred_root = Path(args.pred_step_dir)
        for idx, item in enumerate(items, start=1):
            sample_id = item["id"]
            gt_step = sample_id_to_step_path(gt_root, sample_id)
            pred_step = sample_id_to_step_path(pred_root, sample_id, suffix=args.pred_suffix)
            details.append(evaluate_pair(
                sample_id, gt_step, pred_step,
                sample_points=args.sample_points,
                tess_tol=args.tess_tol,
                q_bits=args.q,
                seed=args.seed,
            ))
            if args.checkpoint_every and idx % args.checkpoint_every == 0:
                write_report(report_path, details, args)
                if args.csv:
                    write_csv(Path(args.csv), details)
                print(f"[checkpoint] {idx}/{len(items)} -> {report_path}", flush=True)
    else:
        parser.error("Use either --gt/--pred or --dataset_json/--gt_step_dir/--pred_step_dir")

    report = write_report(report_path, details, args)
    if args.csv:
        write_csv(Path(args.csv), details)

    print(json.dumps(report["summary"], ensure_ascii=False, indent=2))
    print(f"Report: {report_path}")
    if args.csv:
        print(f"CSV: {args.csv}")
    return 0 if report["summary"]["failed"] == 0 else 1


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
