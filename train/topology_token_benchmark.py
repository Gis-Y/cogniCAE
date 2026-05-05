#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Token-level topology benchmark for BRep sequence representations.

This script intentionally does not generate or read STEP files. It checks the
representation itself:

  normalized JSON -> token sequence -> decoded JSON

and compares quantized canonical topology before and after the codec. Use it
alongside cad_benchmark.py so CAD-kernel sewing/readback effects are not mixed
with token representation errors.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from collections import Counter
from pathlib import Path
from typing import Any

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass


def _ensure_train_on_path() -> None:
    script_dir = Path(__file__).resolve().parent
    if str(script_dir) not in sys.path:
        sys.path.insert(0, str(script_dir))


def _codec(representation: str):
    if representation == "v2":
        from cad_sequence_v2 import decode_model, encode_model, sequence_stats
    else:
        from cad_sequence import decode_model, encode_model, sequence_stats
    return encode_model, decode_model, sequence_stats


def _iter_json_files(json_root: Path, limit_subdirs: set[str] | None):
    for path in sorted(json_root.rglob("*.json")):
        if path.name.startswith("_"):
            continue
        rel = path.relative_to(json_root)
        subdir = rel.parts[0] if len(rel.parts) > 1 else ""
        if limit_subdirs and subdir not in limit_subdirs:
            continue
        yield path


def _load_dataset_items(path: Path) -> list[dict[str, Any]]:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, list):
        raise ValueError(f"Dataset JSON must contain a list: {path}")
    return data


def _json_path_from_sample_id(json_root: Path, sample_id: str) -> Path:
    if "__" in sample_id:
        folder, stem = sample_id.split("__", 1)
        return json_root / folder / f"{stem}.json"
    return json_root / f"{sample_id}.json"


def _sample_id(json_root: Path, json_path: Path) -> str:
    rel = json_path.relative_to(json_root)
    if len(rel.parts) > 1:
        return f"{rel.parts[0]}__{json_path.stem}"
    return json_path.stem


def _qpoint(point: Any, q: int) -> tuple[int, int, int]:
    from cad_sequence import quantize_point

    return tuple(quantize_point(point, q=q))


def _qnormal(normal: Any, q: int) -> tuple[int, int, int]:
    from cad_sequence import quantize_normal

    if normal is None:
        normal = [0.0, 0.0, 1.0]
    return tuple(quantize_normal(normal, q=q))


def _edge_key(edge_type: str, p1: tuple[int, int, int], p2: tuple[int, int, int],
              mid: tuple[int, int, int] | None) -> tuple[Any, ...]:
    lo, hi = (p1, p2) if p1 <= p2 else (p2, p1)
    if edge_type == "arc":
        return ("arc", lo, hi, mid or (0, 0, 0))
    return ("line", lo, hi)


def _signed_edge_ref(edge_type: str, p1: tuple[int, int, int], p2: tuple[int, int, int],
                     mid: tuple[int, int, int] | None) -> tuple[Any, ...]:
    key = _edge_key(edge_type, p1, p2, mid)
    lo, hi = key[1], key[2]
    sign = "+" if (p1, p2) == (lo, hi) else "-"
    return (sign, key)


def canonical_topology(data: dict[str, Any], q: int = 14,
                       include_normals: bool = True) -> dict[str, Any]:
    """Return order-independent quantized topology from v1-shaped JSON."""
    all_face_edges = data.get("all_face_edges", [])
    face_normals = data.get("face_normals", [])

    vertices: set[tuple[int, int, int]] = set()
    edges: set[tuple[Any, ...]] = set()
    edge_incidence: Counter[tuple[Any, ...]] = Counter()
    signed_incidence: Counter[tuple[Any, ...]] = Counter()
    face_signatures: list[tuple[Any, ...]] = []
    face_loop_lengths: list[int] = []
    dropped_degenerate_edges = 0

    for face_idx, face in enumerate(all_face_edges):
        loop_refs: list[tuple[Any, ...]] = []
        for edge in face:
            if "p1" not in edge or "p2" not in edge:
                continue
            edge_type = edge.get("type", "line")
            if edge_type not in ("line", "arc"):
                continue
            p1 = _qpoint(edge["p1"], q)
            p2 = _qpoint(edge["p2"], q)
            if p1 == p2:
                dropped_degenerate_edges += 1
                continue
            mid = _qpoint(edge["pm"], q) if edge_type == "arc" and "pm" in edge else None

            vertices.add(p1)
            vertices.add(p2)
            key = _edge_key(edge_type, p1, p2, mid)
            signed_ref = _signed_edge_ref(edge_type, p1, p2, mid)
            edges.add(key)
            edge_incidence[key] += 1
            signed_incidence[signed_ref] += 1
            loop_refs.append(signed_ref)

        if not loop_refs:
            continue
        normal = None
        if face_idx < len(face_normals):
            normal = face_normals[face_idx]
        if include_normals:
            face_sig = (_qnormal(normal, q), tuple(loop_refs))
        else:
            face_sig = (tuple(loop_refs),)
        face_signatures.append(face_sig)
        face_loop_lengths.append(len(loop_refs))

    return {
        "n_vertices": len(vertices),
        "n_global_edges": len(edges),
        "n_faces": len(face_signatures),
        "n_loop_refs": sum(face_loop_lengths),
        "n_face_loops": len(face_loop_lengths),
        "face_loop_lengths": sorted(face_loop_lengths),
        "vertices": sorted(vertices),
        "edges": sorted(edges),
        "edge_incidence": sorted(edge_incidence.items()),
        "signed_incidence": sorted(signed_incidence.items()),
        "face_signatures": sorted(face_signatures),
        "dropped_degenerate_edges": dropped_degenerate_edges,
    }


def _counts(topo: dict[str, Any]) -> dict[str, int]:
    return {
        "n_vertices": topo["n_vertices"],
        "n_global_edges": topo["n_global_edges"],
        "n_faces": topo["n_faces"],
        "n_loop_refs": topo["n_loop_refs"],
    }


def evaluate_json(json_path: Path, sample_id: str, representation: str, q: int,
                  include_normals: bool) -> dict[str, Any]:
    encode_model, decode_model, sequence_stats = _codec(representation)
    rec: dict[str, Any] = {
        "id": sample_id,
        "json": str(json_path),
        "representation": representation,
        "q_bits": q,
    }
    try:
        with open(json_path, "r", encoding="utf-8") as f:
            raw = json.load(f)
    except Exception as exc:
        rec["error"] = f"json_read_failed: {exc}"
        return rec

    raw_topo = canonical_topology(raw, q=q, include_normals=include_normals)
    rec["raw_counts"] = _counts(raw_topo)

    seq = encode_model(raw, q=q)
    if not seq:
        rec["error"] = "encode_failed"
        return rec
    rec["sequence"] = sequence_stats(seq)

    decoded = decode_model(seq, q=q)
    if not decoded:
        rec["error"] = "decode_failed"
        return rec
    rec["decode_errors"] = decoded.get("decode_errors", [])

    decoded_topo = canonical_topology(decoded, q=q, include_normals=include_normals)
    rec["decoded_counts"] = _counts(decoded_topo)
    rec["degenerate_edges"] = {
        "raw_dropped": raw_topo["dropped_degenerate_edges"],
        "decoded_dropped": decoded_topo["dropped_degenerate_edges"],
        "removed_by_codec": (
            raw_topo["dropped_degenerate_edges"]
            - decoded_topo["dropped_degenerate_edges"]
        ),
    }

    structural_count_exact = rec["raw_counts"] == rec["decoded_counts"]
    vertices_exact = raw_topo["vertices"] == decoded_topo["vertices"]
    edges_exact = raw_topo["edges"] == decoded_topo["edges"]
    edge_incidence_exact = raw_topo["edge_incidence"] == decoded_topo["edge_incidence"]
    signed_incidence_exact = raw_topo["signed_incidence"] == decoded_topo["signed_incidence"]
    face_loop_exact = raw_topo["face_signatures"] == decoded_topo["face_signatures"]
    topology_graph_exact = (
        structural_count_exact and vertices_exact and edges_exact
        and edge_incidence_exact and signed_incidence_exact
    )

    rec["metrics"] = {
        "structural_count_exact": structural_count_exact,
        "vertices_exact": vertices_exact,
        "edges_exact": edges_exact,
        "edge_incidence_exact": edge_incidence_exact,
        "signed_incidence_exact": signed_incidence_exact,
        "face_loop_exact": face_loop_exact,
        "topology_graph_exact": topology_graph_exact,
        "topology_exact": topology_graph_exact and face_loop_exact,
    }
    rec["count_diff"] = {
        key: rec["decoded_counts"][key] - rec["raw_counts"][key]
        for key in rec["raw_counts"]
    }
    return rec


def _avg(values: list[int | float | None]) -> float | None:
    vals = [float(v) for v in values if v is not None]
    return round(sum(vals) / len(vals), 6) if vals else None


def summarize(records: list[dict[str, Any]]) -> dict[str, Any]:
    total = len(records)
    ok = [r for r in records if "error" not in r]

    def rate(key: str) -> float:
        if not total:
            return 0.0
        return round(sum(1 for r in ok if r.get("metrics", {}).get(key)) / total, 6)

    return {
        "total": total,
        "ok": len(ok),
        "failed": total - len(ok),
        "topology_exact_rate": rate("topology_exact"),
        "topology_graph_exact_rate": rate("topology_graph_exact"),
        "structural_count_exact_rate": rate("structural_count_exact"),
        "vertices_exact_rate": rate("vertices_exact"),
        "edges_exact_rate": rate("edges_exact"),
        "edge_incidence_exact_rate": rate("edge_incidence_exact"),
        "signed_incidence_exact_rate": rate("signed_incidence_exact"),
        "face_loop_exact_rate": rate("face_loop_exact"),
        "total_raw_degenerate_edges_removed": sum(
            r.get("degenerate_edges", {}).get("removed_by_codec", 0) for r in ok
        ),
        "avg_abs_vertex_count_error": _avg([abs(r.get("count_diff", {}).get("n_vertices", 0)) for r in ok]),
        "avg_abs_edge_count_error": _avg([abs(r.get("count_diff", {}).get("n_global_edges", 0)) for r in ok]),
        "avg_abs_face_count_error": _avg([abs(r.get("count_diff", {}).get("n_faces", 0)) for r in ok]),
        "avg_abs_loop_ref_count_error": _avg([abs(r.get("count_diff", {}).get("n_loop_refs", 0)) for r in ok]),
    }


def flatten_record(rec: dict[str, Any]) -> dict[str, Any]:
    row = {
        "id": rec.get("id"),
        "json": rec.get("json"),
        "representation": rec.get("representation"),
        "q_bits": rec.get("q_bits"),
        "error": rec.get("error"),
    }
    for prefix in ("raw_counts", "decoded_counts", "degenerate_edges", "metrics", "count_diff", "sequence"):
        values = rec.get(prefix, {})
        if isinstance(values, dict):
            for key, value in values.items():
                row[f"{prefix}.{key}"] = value
    return row


def write_csv(path: Path, records: list[dict[str, Any]]) -> None:
    rows = [flatten_record(r) for r in records]
    keys = sorted({k for row in rows for k in row})
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description="Token-level topology benchmark.")
    parser.add_argument("--json_root", required=True)
    parser.add_argument("--dataset_json", nargs="+", default=None)
    parser.add_argument("--limit_subdirs", nargs="*", default=None)
    parser.add_argument("--representation", choices=["v1", "v2"], default="v2")
    parser.add_argument("--q", type=int, default=14)
    parser.add_argument("--ignore_normals", action="store_true")
    parser.add_argument("--report", default="topology_token_report.json")
    parser.add_argument("--csv", default=None)
    args = parser.parse_args()

    _ensure_train_on_path()

    json_root = Path(args.json_root)
    if args.dataset_json:
        files = []
        for dataset_json in args.dataset_json:
            for item in _load_dataset_items(Path(dataset_json)):
                files.append((_json_path_from_sample_id(json_root, item["id"]), item["id"]))
    else:
        limit_subdirs = set(args.limit_subdirs) if args.limit_subdirs else None
        files = [(p, _sample_id(json_root, p)) for p in _iter_json_files(json_root, limit_subdirs)]

    records = [
        evaluate_json(
            json_path=path,
            sample_id=sample_id,
            representation=args.representation,
            q=args.q,
            include_normals=not args.ignore_normals,
        )
        for path, sample_id in files
    ]

    report = {
        "summary": summarize(records),
        "settings": {
            "representation": args.representation,
            "q_bits": args.q,
            "include_normals": not args.ignore_normals,
        },
        "details": records,
    }

    report_path = Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    with open(report_path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    if args.csv:
        write_csv(Path(args.csv), records)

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
