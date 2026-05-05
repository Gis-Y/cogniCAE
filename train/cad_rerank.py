#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
CAD-aware reranking helpers for generated BRep sequences.

This module is intentionally dependency-light. It scores candidate sequences by
grammar validity and basic CAD plausibility before the heavier OCC/STEP checks.
"""

from __future__ import annotations

from dataclasses import dataclass, asdict
from typing import Iterable, Optional

from cad_sequence import DEFAULT_Q


@dataclass
class CandidateScore:
    index: int
    score: float
    parse_ok: bool
    representation: str
    n_faces: int = 0
    n_edges: int = 0
    grammar_errors: int = 0
    free_edge_proxy: int = 0
    reason: str = ""


def _decode(seq: str, q: int):
    if "<vs>" in seq or "<es>" in seq:
        from cad_sequence_v2 import decode_model
        return "v2", decode_model(seq, q=q, strict=False)
    from cad_sequence import decode_model
    return "v1", decode_model(seq, q=q)


def _edge_key(edge: dict):
    p1 = tuple(round(float(x), 3) for x in edge.get("p1", []))
    p2 = tuple(round(float(x), 3) for x in edge.get("p2", []))
    if p1 > p2:
        p1, p2 = p2, p1
    if edge.get("type") == "arc":
        pm = tuple(round(float(x), 3) for x in edge.get("pm", []))
        return ("arc", p1, pm, p2)
    return ("line", p1, p2)


def _free_edge_proxy(raw: dict) -> int:
    counts = {}
    for face in raw.get("all_face_edges", []):
        for edge in face:
            key = _edge_key(edge)
            counts[key] = counts.get(key, 0) + 1
    return sum(1 for count in counts.values() if count == 1)


def score_candidate(seq: str, index: int = 0, q: int = DEFAULT_Q,
                    expected_faces: Optional[int] = None,
                    expected_edges: Optional[int] = None) -> CandidateScore:
    try:
        representation, raw = _decode(seq, q=q)
    except Exception as exc:
        return CandidateScore(
            index=index, score=-1e9, parse_ok=False, representation="unknown",
            reason=f"decode_exception: {exc}",
        )

    if raw is None:
        return CandidateScore(
            index=index, score=-1e9, parse_ok=False, representation=representation,
            reason="decode_failed",
        )

    faces = raw.get("all_face_edges", [])
    n_faces = len(faces)
    n_edges = sum(len(face) for face in faces)
    grammar_errors = len(raw.get("decode_errors", []))
    free_proxy = _free_edge_proxy(raw)

    score = 1000.0
    score -= grammar_errors * 120.0
    score -= free_proxy * 4.0
    score -= abs(n_faces - expected_faces) * 8.0 if expected_faces is not None else 0.0
    score -= abs(n_edges - expected_edges) * 2.0 if expected_edges is not None else 0.0
    score += 25.0 if representation == "v2" else 0.0
    if n_faces == 0 or n_edges == 0:
        score -= 500.0

    return CandidateScore(
        index=index,
        score=score,
        parse_ok=True,
        representation=representation,
        n_faces=n_faces,
        n_edges=n_edges,
        grammar_errors=grammar_errors,
        free_edge_proxy=free_proxy,
        reason="ok",
    )


def rerank_candidates(candidates: Iterable[str], q: int = DEFAULT_Q,
                      expected_faces: Optional[int] = None,
                      expected_edges: Optional[int] = None):
    scored = [
        score_candidate(
            seq, index=i, q=q,
            expected_faces=expected_faces,
            expected_edges=expected_edges,
        )
        for i, seq in enumerate(candidates)
    ]
    return sorted(scored, key=lambda item: item.score, reverse=True)


def best_candidate(candidates: Iterable[str], q: int = DEFAULT_Q,
                   expected_faces: Optional[int] = None,
                   expected_edges: Optional[int] = None):
    seqs = list(candidates)
    ranked = rerank_candidates(
        seqs, q=q, expected_faces=expected_faces, expected_edges=expected_edges
    )
    if not ranked:
        return None, None
    best = ranked[0]
    return seqs[best.index], asdict(best)

