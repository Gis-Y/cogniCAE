#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Summarize post-export candidate selection from roundtrip STEP logs.

The STEP generator writes lines such as:
  [postcheck] candidate=main, bbox_violation=0.000000
  [postcheck] selected candidate=main

This script turns those logs into a compact JSON/CSV table so the CAD-aware
reranking trigger rate can be reported in experiments.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import re
import sys
from collections import Counter
from pathlib import Path
from typing import Any

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


CANDIDATE_RE = re.compile(r"\[postcheck\]\s+candidate=([^,\s]+),\s+bbox_violation=([0-9.eE+-]+|inf)")
SELECTED_RE = re.compile(r"\[postcheck\]\s+selected(?: best)? candidate=([^,\s]+)")


def _sample_id(root: Path, log_path: Path) -> str:
    rel = log_path.relative_to(root)
    stem = log_path.stem.replace("_roundtrip", "")
    if len(rel.parts) > 1:
        return f"{rel.parts[0]}__{stem}"
    return stem


def parse_log(root: Path, log_path: Path) -> dict[str, Any]:
    text = log_path.read_text(encoding="utf-8", errors="ignore")
    candidates = []
    for name, score in CANDIDATE_RE.findall(text):
        try:
            score_value = float(score)
        except Exception:
            score_value = None
        candidates.append({"candidate": name, "bbox_violation": score_value})

    selected = None
    matches = SELECTED_RE.findall(text)
    if matches:
        selected = matches[-1]

    return {
        "id": _sample_id(root, log_path),
        "log": str(log_path),
        "selected": selected,
        "n_candidates": len(candidates),
        "bbox_violation_main": next(
            (c["bbox_violation"] for c in candidates if c["candidate"] == "main"),
            None,
        ),
        "candidates": candidates,
    }


def flatten(row: dict[str, Any]) -> dict[str, Any]:
    out = {k: v for k, v in row.items() if k != "candidates"}
    out["candidates"] = ";".join(
        f"{c['candidate']}={c['bbox_violation']}" for c in row.get("candidates", [])
    )
    return out


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    flat = [flatten(r) for r in rows]
    keys = sorted({k for row in flat for k in row})
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(flat)


def main() -> int:
    parser = argparse.ArgumentParser(description="Summarize postcheck candidate selections.")
    parser.add_argument("--roundtrip_root", required=True)
    parser.add_argument("--output", default="postcheck_candidates.json")
    parser.add_argument("--csv", default=None)
    args = parser.parse_args()

    root = Path(args.roundtrip_root)
    logs = sorted(root.rglob("*_roundtrip.log"))
    rows = [parse_log(root, p) for p in logs]
    selected_counts = Counter(r["selected"] or "missing" for r in rows)
    fallback_rows = [r for r in rows if r["selected"] not in (None, "main")]
    main_violation_rows = [
        r for r in rows
        if r.get("bbox_violation_main") is not None and r["bbox_violation_main"] > 0
    ]

    report = {
        "summary": {
            "total_logs": len(rows),
            "selected_counts": dict(selected_counts),
            "fallback_count": len(fallback_rows),
            "main_bbox_violation_count": len(main_violation_rows),
        },
        "fallbacks": fallback_rows,
        "details": rows,
    }

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with open(output, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    if args.csv:
        write_csv(Path(args.csv), rows)

    print(json.dumps(report["summary"], ensure_ascii=False, indent=2))
    print(f"Output: {output}")
    if args.csv:
        print(f"CSV: {args.csv}")
    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
