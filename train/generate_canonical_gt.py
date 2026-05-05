#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Generate canonical GT STEP files from normalized training JSON files.

The original STP files may use a different coordinate frame. For evaluation,
use STEP files regenerated from the normalized JSON as the canonical GT.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import sys
import time
from pathlib import Path

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def _iter_json_files(json_root: Path, limit_subdirs: set[str] | None):
    for path in sorted(json_root.rglob("*.json")):
        if path.name.startswith("_"):
            continue
        rel = path.relative_to(json_root)
        subdir = rel.parts[0] if len(rel.parts) > 1 else ""
        if limit_subdirs and subdir not in limit_subdirs:
            continue
        yield path


def _output_path(json_path: Path, json_root: Path, output_root: Path | None) -> Path:
    if output_root is None:
        return json_path.with_suffix(".step")
    rel = json_path.relative_to(json_root).with_suffix(".step")
    return output_root / rel


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Generate canonical GT STEP from normalized CAD JSON files."
    )
    parser.add_argument("--json_root", required=True, help="Root containing normalized JSON files.")
    parser.add_argument("--output_root", default=None,
                        help="Optional output root. Defaults to writing beside each JSON.")
    parser.add_argument("--limit_subdirs", nargs="*", default=None,
                        help="Optional subdir allow-list, e.g. 0003 0004.")
    parser.add_argument("--overwrite", action="store_true",
                        help="Regenerate existing STEP files.")
    parser.add_argument("--manifest", default=None,
                        help="Optional manifest JSON path.")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    if str(script_dir) not in sys.path:
        sys.path.insert(0, str(script_dir))

    from step_generate_batch import generate_step_from_edges

    json_root = Path(args.json_root)
    output_root = Path(args.output_root) if args.output_root else None
    limit_subdirs = set(args.limit_subdirs) if args.limit_subdirs else None

    files = list(_iter_json_files(json_root, limit_subdirs))
    print(f"Found {len(files)} normalized JSON files")
    print("GT source: canonical_from_normalized_json")

    results = []
    ok_count = fail_count = skip_count = 0
    start = time.time()

    for idx, json_path in enumerate(files, start=1):
        step_path = _output_path(json_path, json_root, output_root)
        step_path.parent.mkdir(parents=True, exist_ok=True)

        if step_path.exists() and not args.overwrite:
            skip_count += 1
            results.append({
                "json": str(json_path),
                "step": str(step_path),
                "status": "skip_exists",
                "gt_step_source": "canonical_from_normalized_json",
            })
            continue

        print(f"[{idx}/{len(files)}] {json_path} -> {step_path}")
        log_path = step_path.with_suffix(".log")
        try:
            with open(json_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            with open(log_path, "w", encoding="utf-8") as log, contextlib.redirect_stdout(log):
                ok = generate_step_from_edges(
                    data.get("all_face_edges", []),
                    step_path,
                    face_normals=data.get("face_normals"),
                )
            status = "ok" if ok else "generate_failed"
        except Exception as exc:
            ok = False
            status = f"exception: {exc}"

        if ok:
            ok_count += 1
        else:
            fail_count += 1
        results.append({
            "json": str(json_path),
            "step": str(step_path),
            "log": str(log_path),
            "status": status,
            "gt_step_source": "canonical_from_normalized_json",
        })

    summary = {
        "total": len(files),
        "ok": ok_count,
        "failed": fail_count,
        "skipped": skip_count,
        "duration_sec": round(time.time() - start, 2),
        "gt_step_source": "canonical_from_normalized_json",
        "details": results,
    }

    manifest = Path(args.manifest) if args.manifest else (
        (output_root or json_root) / "canonical_gt_manifest.json"
    )
    manifest.parent.mkdir(parents=True, exist_ok=True)
    with open(manifest, "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print(json.dumps({k: v for k, v in summary.items() if k != "details"},
                     ensure_ascii=False, indent=2))
    print(f"Manifest: {manifest}")
    return 0 if fail_count == 0 else 1


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
