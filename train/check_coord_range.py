#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Check coordinate range coverage for JSON BRep data.

The v1/v2 token codecs quantize coordinates into a fixed range. Any coordinate
outside that range is clamped during tokenization, so this script is a required
sanity check before training or benchmarking roundtrips.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def iter_json_files(root: Path, limit_subdirs: set[str] | None = None):
    for path in sorted(root.glob("*/*.json")):
        if limit_subdirs and path.parent.name not in limit_subdirs:
            continue
        yield path


def sample_id_from_path(path: Path) -> str:
    return f"{path.parent.name}__{path.stem}"


def load_split_ids(paths: list[Path]) -> set[str] | None:
    if not paths:
        return None
    ids: set[str] = set()
    for path in paths:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, list):
            raise ValueError(f"Split JSON must contain a list: {path}")
        ids.update(str(item["id"]) for item in data)
    return ids


def point_values(raw: dict[str, Any]):
    for face_edges in raw.get("all_face_edges", []):
        for edge in face_edges:
            for key in ("p1", "p2", "pm"):
                p = edge.get(key)
                if p is not None:
                    for value in p:
                        yield float(value)


def analyze_file(path: Path, coord_range: float) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    vals = list(point_values(raw))
    abs_vals = [abs(v) for v in vals if math.isfinite(v)]
    oor = [v for v in vals if math.isfinite(v) and abs(v) > coord_range]
    return {
        "id": sample_id_from_path(path),
        "project": path.parent.name,
        "json": str(path),
        "n_coords": len(vals),
        "out_of_range_coords": len(oor),
        "out_of_range_rate": round(len(oor) / len(vals), 6) if vals else 0.0,
        "max_abs_coord": round(max(abs_vals), 6) if abs_vals else 0.0,
        "max_over_range": round(max(abs_vals) - coord_range, 6) if abs_vals else 0.0,
    }


def summarize(rows: list[dict[str, Any]], coord_range: float) -> dict[str, Any]:
    total = len(rows)
    affected = [r for r in rows if r["out_of_range_coords"] > 0]
    max_abs = max((r["max_abs_coord"] for r in rows), default=0.0)
    total_coords = sum(r["n_coords"] for r in rows)
    total_oor = sum(r["out_of_range_coords"] for r in rows)
    by_project: dict[str, dict[str, Any]] = {}
    grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for row in rows:
        grouped[row["project"]].append(row)
    for project, project_rows in sorted(grouped.items()):
        n = len(project_rows)
        n_affected = sum(1 for r in project_rows if r["out_of_range_coords"] > 0)
        by_project[project] = {
            "total": n,
            "affected": n_affected,
            "affected_rate": round(n_affected / n, 6) if n else 0.0,
            "max_abs_coord": max((r["max_abs_coord"] for r in project_rows), default=0.0),
            "out_of_range_coords": sum(r["out_of_range_coords"] for r in project_rows),
        }
    return {
        "coord_range": coord_range,
        "total_samples": total,
        "affected_samples": len(affected),
        "affected_rate": round(len(affected) / total, 6) if total else 0.0,
        "total_coords": total_coords,
        "out_of_range_coords": total_oor,
        "out_of_range_coord_rate": round(total_oor / total_coords, 6) if total_coords else 0.0,
        "max_abs_coord": max_abs,
        "required_symmetric_range": math.ceil(max_abs),
        "by_project": by_project,
    }


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    fields = [
        "id", "project", "json", "n_coords", "out_of_range_coords",
        "out_of_range_rate", "max_abs_coord", "max_over_range",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json_root", required=True)
    parser.add_argument("--coord_range", type=float, default=8000.0)
    parser.add_argument("--limit_subdirs", nargs="*", default=None)
    parser.add_argument("--split_jsons", nargs="*", default=None)
    parser.add_argument("--output", required=True)
    parser.add_argument("--csv", default=None)
    args = parser.parse_args()

    split_ids = load_split_ids([Path(p) for p in (args.split_jsons or [])])
    limit_subdirs = set(args.limit_subdirs) if args.limit_subdirs else None

    rows = []
    for path in iter_json_files(Path(args.json_root), limit_subdirs=limit_subdirs):
        sid = sample_id_from_path(path)
        if split_ids is not None and sid not in split_ids:
            continue
        rows.append(analyze_file(path, coord_range=args.coord_range))

    rows.sort(key=lambda r: (r["out_of_range_coords"], r["max_abs_coord"]), reverse=True)
    output = {
        "summary": summarize(rows, coord_range=args.coord_range),
        "worst_samples": rows[:100],
    }
    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        json.dump(output, f, ensure_ascii=False, indent=2)
    if args.csv:
        write_csv(Path(args.csv), rows)

    print(json.dumps(output["summary"], ensure_ascii=False, indent=2))
    print(f"Output: {output_path}")
    if args.csv:
        print(f"CSV: {args.csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
