#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Filter dataset split JSON files by coordinate range diagnostics."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def load_bad_ids(coord_csv: Path) -> set[str]:
    bad: set[str] = set()
    with open(coord_csv, "r", encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            if int(float(row.get("out_of_range_coords") or 0)) > 0:
                bad.add(str(row["id"]))
    return bad


def load_split(path: Path) -> list[dict]:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, list):
        raise ValueError(f"Split JSON must contain a list: {path}")
    return data


def write_split(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(rows, f, ensure_ascii=False, indent=2)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--split_dir", required=True)
    parser.add_argument("--coord_csv", required=True)
    parser.add_argument("--output_dir", required=True)
    parser.add_argument("--suffix", default="_inrange")
    args = parser.parse_args()

    split_dir = Path(args.split_dir)
    output_dir = Path(args.output_dir)
    bad_ids = load_bad_ids(Path(args.coord_csv))

    summary = {
        "coord_csv": args.coord_csv,
        "excluded_out_of_range_samples": len(bad_ids),
        "splits": {},
    }

    all_rows = []
    repair_rows = []
    for name in ("train", "val", "test", "all"):
        src = split_dir / f"{name}_clean.json"
        if not src.exists():
            continue
        rows = load_split(src)
        kept = [r for r in rows if str(r["id"]) not in bad_ids]
        removed = [r for r in rows if str(r["id"]) in bad_ids]
        write_split(output_dir / f"{name}_clean{args.suffix}.json", kept)
        if name != "all":
            all_rows.extend(kept)
            repair_rows.extend(removed)
        summary["splits"][name] = {
            "input": len(rows),
            "kept": len(kept),
            "removed": len(removed),
            "kept_rate": round(len(kept) / len(rows), 6) if rows else 0.0,
        }

    # Keep an explicit repair set for reporting and future local-coordinate work.
    write_split(output_dir / "coord_out_of_range_repair_set.json", repair_rows)
    with open(output_dir / "coord_range_filter_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"Output: {output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
