#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Build clean benchmark splits from full dataset splits and GT STEP validation.

Full splits are kept for training. Clean splits are for CAD benchmark metrics:
  occ_read_ok == True, shape_valid == True, free_edges == 0

Each full sample is annotated with GT quality fields so experiments can report
full-set and clean-set results without ambiguity.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from pathlib import Path
from typing import Any

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def _as_bool(value: Any) -> bool | None:
    if isinstance(value, bool):
        return value
    if value is None:
        return None
    s = str(value).strip().lower()
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    return None


def _as_int(value: Any) -> int | None:
    try:
        if value in ("", None):
            return None
        return int(float(value))
    except Exception:
        return None


def load_validation(csv_path: Path) -> dict[str, dict[str, Any]]:
    rows = {}
    with open(csv_path, "r", encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            sid = row.get("id")
            if not sid:
                continue
            occ = _as_bool(row.get("occ_read_ok"))
            valid = _as_bool(row.get("shape_valid"))
            free_edges = _as_int(row.get("free_edges"))
            if occ is True and valid is True and free_edges == 0:
                quality = "clean"
            elif occ is True:
                quality = "repair_needed"
            else:
                quality = "invalid"
            rows[sid] = {
                "gt_occ_read_ok": occ,
                "gt_shape_valid": valid,
                "gt_free_edges": free_edges,
                "gt_quality": quality,
                "gt_step": row.get("step"),
                "gt_n_faces": _as_int(row.get("n_faces")),
                "gt_n_edges": _as_int(row.get("n_edges")),
                "gt_n_vertices": _as_int(row.get("n_vertices")),
            }
    return rows


def load_split(path: Path) -> list[dict[str, Any]]:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, list):
        raise ValueError(f"Split JSON must contain a list: {path}")
    return data


def annotate_samples(samples: list[dict[str, Any]],
                     validation: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
    out = []
    for sample in samples:
        rec = dict(sample)
        labels = validation.get(rec.get("id"))
        if labels is None:
            labels = {
                "gt_occ_read_ok": False,
                "gt_shape_valid": False,
                "gt_free_edges": None,
                "gt_quality": "missing_validation",
                "gt_step": None,
                "gt_n_faces": None,
                "gt_n_edges": None,
                "gt_n_vertices": None,
            }
        rec.update(labels)
        out.append(rec)
    return out


def quality_counts(samples: list[dict[str, Any]]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for sample in samples:
        key = sample.get("gt_quality", "unknown")
        counts[key] = counts.get(key, 0) + 1
    return dict(sorted(counts.items()))


def summarize_split(name: str, full: list[dict[str, Any]],
                    clean: list[dict[str, Any]]) -> dict[str, Any]:
    total = len(full)
    return {
        "split": name,
        "full": total,
        "clean": len(clean),
        "clean_rate": round(len(clean) / total, 6) if total else 0,
        "quality_counts": quality_counts(full),
        "projects": sorted({s.get("project_id") for s in full}),
        "clean_projects": sorted({s.get("project_id") for s in clean}),
    }


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


def write_labels_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    keys = [
        "id", "split", "project_id", "difficulty", "gt_quality",
        "gt_occ_read_ok", "gt_shape_valid", "gt_free_edges",
        "gt_step", "gt_n_faces", "gt_n_edges", "gt_n_vertices",
        "image", "json",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k) for k in keys})


def main() -> int:
    parser = argparse.ArgumentParser(description="Build clean benchmark splits.")
    parser.add_argument("--split_dir", required=True,
                        help="Directory containing train.json/val.json/test.json.")
    parser.add_argument("--validation_csv", required=True,
                        help="CSV from validate_step_corpus.py.")
    parser.add_argument("--output_dir", required=True)
    parser.add_argument("--write_annotated_full", action="store_true")
    args = parser.parse_args()

    split_dir = Path(args.split_dir)
    output_dir = Path(args.output_dir)
    validation = load_validation(Path(args.validation_csv))

    all_full = []
    all_clean = []
    summaries = []
    label_rows = []

    for split in ("train", "val", "test"):
        full = annotate_samples(load_split(split_dir / f"{split}.json"), validation)
        for sample in full:
            sample["split"] = split
        clean = [s for s in full if s.get("gt_quality") == "clean"]

        if args.write_annotated_full:
            write_json(output_dir / f"{split}_full_annotated.json", full)
        write_json(output_dir / f"{split}_clean.json", clean)

        summaries.append(summarize_split(split, full, clean))
        all_full.extend(full)
        all_clean.extend(clean)
        label_rows.extend(full)

    write_json(output_dir / "all_clean.json", all_clean)
    if args.write_annotated_full:
        write_json(output_dir / "all_full_annotated.json", all_full)
    write_labels_csv(output_dir / "gt_quality_labels.csv", label_rows)

    all_summary = summarize_split("all", all_full, all_clean)
    report = {
        "summary": summaries + [all_summary],
        "clean_definition": {
            "gt_occ_read_ok": True,
            "gt_shape_valid": True,
            "gt_free_edges": 0,
        },
    }
    write_json(output_dir / "clean_split_summary.json", report)

    print(json.dumps(report["summary"], ensure_ascii=False, indent=2))
    print(f"Output: {output_dir}")
    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
