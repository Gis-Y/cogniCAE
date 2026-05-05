#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Generate roundtrip STEP files from normalized JSON through v1/v2 token codecs.

This is useful as an upper-bound test for the representation:
  JSON -> token -> decoded JSON -> STEP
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


def _codec(representation: str):
    if representation == "v2":
        from cad_sequence_v2 import decode_model, encode_model, sequence_stats
    else:
        from cad_sequence import decode_model, encode_model, sequence_stats
    return encode_model, decode_model, sequence_stats


def _output_path(json_path: Path, json_root: Path, output_root: Path) -> Path:
    rel = json_path.relative_to(json_root)
    return (output_root / rel).with_name(f"{json_path.stem}_roundtrip.step")


def _reference_step_path(json_path: Path, json_root: Path, reference_step_root: Path | None) -> Path | None:
    if reference_step_root is None:
        path = json_path.with_suffix(".step")
    else:
        path = (reference_step_root / json_path.relative_to(json_root)).with_suffix(".step")
    return path if path.exists() else None


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate codec roundtrip STEP files.")
    parser.add_argument("--json_root", required=True)
    parser.add_argument("--output_root", required=True)
    parser.add_argument("--representation", choices=["v1", "v2"], default="v2")
    parser.add_argument("--q", type=int, default=14)
    parser.add_argument("--limit_subdirs", nargs="*", default=None)
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument("--manifest", default=None)
    parser.add_argument("--reference_step_root", default=None,
                        help="Optional canonical STEP root for postcheck reranking.")
    parser.add_argument("--no_reference_step", action="store_true",
                        help="Do not use canonical STEP bbox during roundtrip postcheck.")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    if str(script_dir) not in sys.path:
        sys.path.insert(0, str(script_dir))

    from step_generate_batch import generate_step_from_edges

    encode_model, decode_model, sequence_stats = _codec(args.representation)
    json_root = Path(args.json_root)
    output_root = Path(args.output_root)
    reference_step_root = None if args.no_reference_step or not args.reference_step_root else Path(args.reference_step_root)
    limit_subdirs = set(args.limit_subdirs) if args.limit_subdirs else None
    files = list(_iter_json_files(json_root, limit_subdirs))

    print(f"Found {len(files)} JSON files")
    print(f"Representation: {args.representation}")

    start = time.time()
    details = []
    ok_count = fail_count = skip_count = 0

    for idx, json_path in enumerate(files, start=1):
        step_path = _output_path(json_path, json_root, output_root)
        log_path = step_path.with_suffix(".log")
        step_path.parent.mkdir(parents=True, exist_ok=True)
        if step_path.exists() and not args.overwrite:
            skip_count += 1
            details.append({
                "json": str(json_path),
                "step": str(step_path),
                "status": "skip_exists",
            })
            continue

        print(f"[{idx}/{len(files)}] {json_path} -> {step_path}")
        try:
            with open(json_path, "r", encoding="utf-8") as f:
                raw = json.load(f)
            seq = encode_model(raw, q=args.q)
            if not seq:
                raise RuntimeError("encode_failed")
            decoded = decode_model(seq, q=args.q)
            if not decoded:
                raise RuntimeError("decode_failed")
            reference_step = None if args.no_reference_step else _reference_step_path(
                json_path, json_root, reference_step_root
            )
            with open(log_path, "w", encoding="utf-8") as log, contextlib.redirect_stdout(log):
                ok = generate_step_from_edges(
                    decoded["all_face_edges"],
                    step_path,
                    face_normals=decoded.get("face_normals"),
                    reference_step=reference_step,
                )
            status = "ok" if ok else "step_failed"
            stats = sequence_stats(seq)
        except Exception as exc:
            ok = False
            status = f"exception: {exc}"
            stats = {}

        if ok:
            ok_count += 1
        else:
            fail_count += 1
        details.append({
            "json": str(json_path),
            "step": str(step_path),
            "log": str(log_path),
            "status": status,
            "representation": args.representation,
            "stats": stats,
        })

    summary = {
        "total": len(files),
        "ok": ok_count,
        "failed": fail_count,
        "skipped": skip_count,
        "representation": args.representation,
        "q_bits": args.q,
        "duration_sec": round(time.time() - start, 2),
        "details": details,
    }
    manifest = Path(args.manifest) if args.manifest else output_root / "roundtrip_manifest.json"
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
