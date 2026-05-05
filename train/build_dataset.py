#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
数据集构建器
===========
将 (JSON, 二维图纸) 配对数据转换为 Qwen3.5-9B 微调所需的 LLaVA 格式训练数据

目录结构要求:
  json_dir/
  ├── 0001/
  │   ├── json_000001.json
  │   └── json_000002.json
  └── 0002/
      └── json_000001.json

  img_dir/（子文件夹结构与 json_dir 一致）
  ├── 0001/
  │   ├── sheet_01.png
  │   └── sheet_02.png
  └── 0002/
      └── sheet_01.png

命名对应规则:
  json_000001.json  →  sheet_01.png  （提取末尾数字，用2位补零）
  json_000002.json  →  sheet_02.png

输出:
  output_dir/
  ├── train.json
  ├── val.json
  ├── test.json
  └── stats.json

用法:
  python build_dataset.py \
    --json_dir ./json_data \
    --img_dir  ./drawings  \
    --output_dir ./dataset \
    --q 14 \
    --val_ratio 0.1 \
    --test_ratio 0.1
"""

import json
import os
import re
import random
import argparse
import sys
from pathlib import Path
from collections import defaultdict

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

from cad_sequence import (
    encode_model as encode_model_v1,
    sequence_stats as sequence_stats_v1,
    precision_report, DEFAULT_Q
)
from cad_sequence_v2 import (
    encode_model as encode_model_v2,
    sequence_stats as sequence_stats_v2,
    SPECIAL_TOKENS as SPECIAL_TOKENS_V2,
)

# ============================================================
# 配置
# ============================================================

SYSTEM_PROMPT = (
    "You are a curtain wall CAD reverse engineering assistant.\n"
    "Input: A 2D engineering drawing (grey background) containing orthographic views and a 3D wireframe preview.\n\n"
    "Color Semantics:\n"
    "- Yellow: Visible edges and main solid outlines.\n"
    "- Green: Hidden features and back edges (Critical for determining complete 3D topology).\n"
    "- Blue/Cyan: Dimensions, angles, and annotations.\n\n"
    "Task:\n"
    "Reconstruct a fully closed 3D BRep model based on the drawing. Use yellow lines for front geometry and green lines to infer occluded back structures. Ensure perfect topological stitching between visible and hidden faces.\n\n"
    "Output Format STRICT RULES (No plain text, BRep sequence ONLY):\n"
    "- <ms> : Model start\n"
    "- <me> : Model end\n"
    "- <fs> : Face start\n"
    "- <fe> : Face end\n"
    "- <fn> nx ny nz : Face normal vector. 14-bit int [0-16383] mapping to [-1.0, 1.0].\n"
    "- <ln> x1 y1 z1 x2 y2 z2 : Line edge. 14-bit int [0-16383] mapping to [-8000, 8000]mm.\n"
    "- <ac> x1 y1 z1 xm ym zm x2 y2 z2 : Arc edge. 14-bit int [0-16383]."
)

SYSTEM_PROMPT_V2 = (
    "You are a curtain wall CAD reverse engineering assistant.\n"
    "Input: A 2D engineering drawing (grey background) containing orthographic views and a 3D wireframe preview.\n\n"
    "Color Semantics:\n"
    "- Yellow: Visible edges and main solid outlines.\n"
    "- Green: Hidden features and back edges.\n"
    "- Blue/Cyan: Dimensions, angles, and annotations.\n\n"
    "Task:\n"
    "Reconstruct a fully closed, editable 3D BRep model from the drawing.\n\n"
    "Output Format STRICT RULES (No plain text, topology-explicit BRep sequence ONLY):\n"
    "- <ms>/<me>: model start/end.\n"
    "- <vs>/<ve>: global vertex table; each <v> is '<v> vid x y z'.\n"
    "- <es>/<ee>: global edge table; line edge is '<e> eid <ln> v1 v2'.\n"
    "- Arc edge is '<e> eid <ac> v1 xm ym zm v2'.\n"
    "- <fs>/<fe>: face start/end; each face contains '<fn> nx ny nz <loop> signed_edge_ids'.\n"
    "- Signed edge ids use +eid or -eid to encode loop orientation.\n"
    "- Coordinates and normals are 14-bit integers in [0, 16383]."
)

USER_PROMPT = "<image>\nExtract the geometry and output the complete 3D BRep sequence."

IMAGE_EXTENSIONS = ['.png', '.jpg', '.jpeg', '.bmp', '.tif', '.tiff']
MAX_SEQ_TOKENS = 6000


def _codec_for_representation(representation: str):
    if representation == "v2":
        return encode_model_v2, sequence_stats_v2
    return encode_model_v1, sequence_stats_v1


def _system_prompt_for_representation(representation: str) -> str:
    return SYSTEM_PROMPT_V2 if representation == "v2" else SYSTEM_PROMPT


def _project_id_from_sample_id(sample_id: str) -> str:
    return sample_id.split("__", 1)[0] if "__" in sample_id else "root"


def _component_family_from_sample_id(sample_id: str) -> str:
    stem = sample_id.split("__", 1)[-1]
    return re.sub(r"[_-]?\d+$", "", stem) or stem


def _difficulty_from_stats(stats: dict) -> str:
    n_faces = stats.get("n_faces", 0)
    n_edges = stats.get("n_edges", stats.get("n_global_edges", 0))
    n_arcs = stats.get("n_arcs", 0)
    n_tokens = stats.get("n_tokens", 0)
    arc_ratio = n_arcs / max(1, n_edges)
    if n_faces <= 6 and n_edges <= 24 and n_tokens <= 700 and arc_ratio <= 0.1:
        return "simple"
    if n_faces <= 16 and n_edges <= 80 and n_tokens <= 2200 and arc_ratio <= 0.3:
        return "medium"
    return "hard"


def _split_samples(samples: list, val_ratio: float, test_ratio: float,
                   split_by: str, seed: int):
    rng = random.Random(seed)
    if split_by == "project":
        groups = defaultdict(list)
        for sample in samples:
            groups[sample.get("project_id", "root")].append(sample)
        keys = list(groups)
        rng.shuffle(keys)
        n = len(samples)
        target_test = max(1, int(n * test_ratio))
        target_val = max(1, int(n * val_ratio))
        test_samples, val_samples, train_samples = [], [], []
        for key in keys:
            bucket = groups[key]
            if len(test_samples) < target_test:
                test_samples.extend(bucket)
            elif len(val_samples) < target_val:
                val_samples.extend(bucket)
            else:
                train_samples.extend(bucket)
        return train_samples, val_samples, test_samples

    shuffled = list(samples)
    rng.shuffle(shuffled)
    n = len(shuffled)
    n_test = max(1, int(n * test_ratio))
    n_val = max(1, int(n * val_ratio))
    return (
        shuffled[n_test + n_val:],
        shuffled[n_test: n_test + n_val],
        shuffled[:n_test],
    )


# ============================================================
# 文件发现与命名映射
# ============================================================

def find_all_json_files(json_dir: str, limit_subdirs: set[str] | None = None) -> list:
    """
    递归查找所有 JSON 文件（跳过 _name_map.json 等辅助文件）
    返回: [(json_path, subdir, json_stem), ...]
      subdir:   相对子目录，如 "0001"（根目录下为空字符串）
      json_stem: 文件名（不含扩展名），如 "json_000001"
    """
    results = []
    root = Path(json_dir)
    for p in sorted(root.rglob('*.json')):
        if p.name.startswith('_'):   # 跳过 _name_map.json / _convert_stats.json
            continue
        rel = p.relative_to(root)
        subdir = str(rel.parent) if str(rel.parent) != '.' else ''
        if limit_subdirs and subdir not in limit_subdirs:
            continue
        results.append((str(p), subdir, p.stem))
    return results


def _json_stem_to_sheet_name(json_stem: str) -> str | None:
    """
    从 JSON 文件名提取序号，转成图纸文件名前缀。
      json_000001  →  sheet_01
      json_000012  →  sheet_12
    规则：提取末尾连续数字，用 2 位补零拼成 sheet_XX。
    """
    m = re.search(r'(\d+)$', json_stem)
    if not m:
        return None
    n = int(m.group(1))
    return f"sheet_{n:02d}"


def find_image(img_dir: str, subdir: str, json_stem: str) -> str | None:
    """
    在 img_dir/subdir/ 下查找与 json_stem 对应的图纸文件。
    json_000001  →  sheet_01.png（或 .jpg 等）
    """
    sheet_name = _json_stem_to_sheet_name(json_stem)
    if sheet_name is None:
        return None

    search_dir = Path(img_dir) / subdir if subdir else Path(img_dir)
    for ext in IMAGE_EXTENSIONS:
        p = search_dir / (sheet_name + ext)
        if p.exists():
            return str(p)
    return None


# ============================================================
# 单条数据处理
# ============================================================

def process_one_sample(json_path: str, img_path: str | None,
                       sample_id: str,
                       q: int = DEFAULT_Q,
                       representation: str = "v1",
                       gt_step_source: str | None = None) -> dict:
    result = {'status': None, 'sample': None, 'stats': {}}

    # 读取 JSON
    try:
        with open(json_path, 'r', encoding='utf-8') as f:
            raw_json = json.load(f)
    except Exception:
        result['status'] = 'skip_read_error'
        return result

    if not raw_json.get('all_face_edges'):
        result['status'] = 'skip_empty_json'
        return result

    # 编码序列
    encode_model, sequence_stats = _codec_for_representation(representation)
    seq = encode_model(raw_json, q=q)
    if seq is None:
        result['status'] = 'skip_encode'
        return result

    stats = sequence_stats(seq)
    result['stats'] = stats

    # 长度过滤
    if stats['n_tokens'] > MAX_SEQ_TOKENS:
        result['status'] = 'skip_too_long'
        return result

    # 图片必须存在
    if img_path is None:
        result['status'] = 'skip_no_image'
        return result

    # ---------------------------------------------------------
    # 构建最终的 Sample
    # ---------------------------------------------------------
    sample = {
        "id": sample_id,
        "image": img_path,
        "representation": representation,
        "project_id": _project_id_from_sample_id(sample_id),
        "component_family": _component_family_from_sample_id(sample_id),
        "difficulty": _difficulty_from_stats(stats),
        "system": _system_prompt_for_representation(representation),
        "conversations": [
            {"from": "human", "value": USER_PROMPT},
            {"from": "gpt",   "value": seq},
        ]
    }
    if gt_step_source:
        sample["gt_step_source"] = gt_step_source

    result['status'] = 'ok'
    result['sample'] = sample
    return result


# ============================================================
# 主流程
# ============================================================

def build_dataset(json_dir: str, img_dir: str, output_dir: str,
                  q: int = 14,
                  val_ratio: float = 0.1,
                  test_ratio: float = 0.1,
                  seed: int = 42,
                  representation: str = "v1",
                  split_by: str = "sample",
                  limit_subdirs: list[str] | None = None,
                  gt_step_source: str | None = None):

    random.seed(seed)
    os.makedirs(output_dir, exist_ok=True)

    limit_set = set(limit_subdirs) if limit_subdirs else None
    all_json = find_all_json_files(json_dir, limit_subdirs=limit_set)
    print(f"找到 {len(all_json)} 个 JSON 文件")

    if not all_json:
        print("未找到任何 JSON 文件，退出")
        return

    all_samples = []
    status_counts = defaultdict(int)
    token_distribution = []
    precision_details = []
    missing_images = []

    for idx, (json_path, subdir, json_stem) in enumerate(all_json):
        img_path = find_image(img_dir, subdir, json_stem)
        sample_id = f"{subdir}__{json_stem}" if subdir else json_stem

        if (idx + 1) % 100 == 0 or idx == 0:
            sheet = _json_stem_to_sheet_name(json_stem) or '?'
            img_ok = '✓' if img_path else '✗'
            print(f"  [{idx+1}/{len(all_json)}] {subdir}/{json_stem} → {sheet}  图纸:{img_ok}")

        result = process_one_sample(
            json_path, img_path, sample_id,
            q=q, representation=representation,
            gt_step_source=gt_step_source,
        )
        status_counts[result['status']] += 1

        if result['status'] == 'skip_no_image':
            missing_images.append((subdir, json_stem))

        if result['status'] == 'ok':
            all_samples.append(result['sample'])
            token_distribution.append(result['stats']['n_tokens'])

            if idx % 50 == 0:
                with open(json_path, 'r', encoding='utf-8') as f:
                    raw = json.load(f)
                prec = precision_report(raw, q=q)
                if 'worst_precision_mm' in prec:
                    precision_details.append({
                        'model': sample_id,
                        'worst_precision_mm': prec['worst_precision_mm'],
                        'avg_precision_mm':   prec['avg_precision_mm'],
                    })

    # 统计
    print(f"\n=== 处理结果 ===")
    for status, count in sorted(status_counts.items()):
        print(f"  {status}: {count}")
    print(f"  有效样本总数: {len(all_samples)}")

    if missing_images:
        print(f"\n  [找不到图纸，前10条]")
        for subdir, stem in missing_images[:10]:
            expected = _json_stem_to_sheet_name(stem) or '?'
            print(f"    {subdir}/{stem}  → 期望: {expected}.*")
        if len(missing_images) > 10:
            print(f"    ... 共 {len(missing_images)} 条")

    if not all_samples:
        print("没有有效样本，退出")
        return

    # 三路分割
    n = len(all_samples)
    train_samples, val_samples, test_samples = _split_samples(
        all_samples, val_ratio=val_ratio, test_ratio=test_ratio,
        split_by=split_by, seed=seed,
    )

    print(f"\n=== 数据集划分 ===")
    print(f"  训练集: {len(train_samples)}")
    print(f"  验证集: {len(val_samples)}")
    print(f"  测试集: {len(test_samples)}")

    def save(samples, name):
        path = os.path.join(output_dir, name)
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(samples, f, ensure_ascii=False, indent=2)
        print(f"  → {path}")

    save(train_samples, 'train.json')
    save(val_samples,   'val.json')
    save(test_samples,  'test.json')

    # stats.json
    stats = {
        'q_bits': q,
        'representation': representation,
        'split_by': split_by,
        'gt_step_source': gt_step_source,
        'limit_subdirs': sorted(limit_set) if limit_set else None,
        'special_tokens': (
            SPECIAL_TOKENS_V2 if representation == 'v2'
            else ["<ms>", "<me>", "<fs>", "<fe>", "<fn>", "<ln>", "<ac>"]
        ),
        'levels': 2 ** q,
        'precision_mm': round(16000 / (2**q - 1), 4),
        'total_samples': n,
        'train_samples': len(train_samples),
        'val_samples':   len(val_samples),
        'test_samples':  len(test_samples),
        'status_counts': dict(status_counts),
        'difficulty_distribution': {
            level: sum(1 for s in all_samples if s.get('difficulty') == level)
            for level in ('simple', 'medium', 'hard')
        },
        'project_count': len({s.get('project_id') for s in all_samples}),
        'component_family_count': len({s.get('component_family') for s in all_samples}),
        'split_projects': {
            'train': sorted({s.get('project_id') for s in train_samples}),
            'val': sorted({s.get('project_id') for s in val_samples}),
            'test': sorted({s.get('project_id') for s in test_samples}),
        },
        'token_distribution': {
            'min':    min(token_distribution),
            'max':    max(token_distribution),
            'mean':   round(sum(token_distribution) / len(token_distribution), 1),
            'median': sorted(token_distribution)[len(token_distribution) // 2],
        },
        'max_seq_tokens_limit': MAX_SEQ_TOKENS,
    }
    stats_path = os.path.join(output_dir, 'stats.json')
    with open(stats_path, 'w', encoding='utf-8') as f:
        json.dump(stats, f, ensure_ascii=False, indent=2)
    print(f"  → {stats_path}")
    print(f"  量化精度: {stats['precision_mm']} mm/step")

    if precision_details:
        worst = max(d['worst_precision_mm'] for d in precision_details)
        avg   = sum(d['avg_precision_mm']   for d in precision_details) / len(precision_details)
        prec_path = os.path.join(output_dir, 'precision_report.json')
        with open(prec_path, 'w', encoding='utf-8') as f:
            json.dump(precision_details, f, ensure_ascii=False, indent=2)
        print(f"  → {prec_path}")
        print(f"  最差精度: {worst:.4f} mm  平均精度: {avg:.4f} mm")

    if token_distribution:
        buckets = defaultdict(int)
        for t in token_distribution:
            b = (t // 1000) * 1000
            buckets[f"{b}-{b+999}"] += 1
        print(f"\n=== Token 分布 ===")
        for k in sorted(buckets, key=lambda x: int(x.split('-')[0])):
            bar = '█' * (buckets[k] * 40 // max(buckets.values()))
            print(f"  {k:>12s}: {buckets[k]:>5d} {bar}")


# ============================================================
# 命令行入口
# ============================================================

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='幕墙 CAD 数据集构建器')
    parser.add_argument('--json_dir',   required=True,  help='JSON 根目录（含子文件夹）')
    parser.add_argument('--img_dir',    required=True,  help='图纸根目录（含子文件夹，结构与 json_dir 一致）')
    parser.add_argument('--output_dir', required=True,  help='输出目录')
    parser.add_argument('--q',          type=int,   default=14,   help='量化位数 (默认: 14)')
    parser.add_argument('--val_ratio',  type=float, default=0.1,  help='验证集比例 (默认: 0.1)')
    parser.add_argument('--test_ratio', type=float, default=0.1,  help='测试集比例 (默认: 0.1)')
    parser.add_argument('--max_tokens', type=int,   default=6000, help='序列最大 token 数 (默认: 6000)')
    parser.add_argument('--seed',       type=int,   default=42,   help='随机种子 (默认: 42)')
    parser.add_argument('--representation', choices=['v1', 'v2'], default='v1',
                        help='CAD sequence representation: v1 baseline or v2 topology-explicit')
    parser.add_argument('--split_by', choices=['sample', 'project'], default='sample',
                        help='Split strategy: sample keeps legacy random split; project prevents project leakage')
    parser.add_argument('--limit_subdirs', nargs='*', default=None,
                        help='Optional subdir allow-list when json_dir/img_dir are dataset roots, e.g. 0003 0004')
    parser.add_argument('--gt_step_source', default=None,
                        help='Optional metadata tag, e.g. canonical_from_normalized_json')
    args = parser.parse_args()

    MAX_SEQ_TOKENS = args.max_tokens

    build_dataset(
        json_dir    = args.json_dir,
        img_dir     = args.img_dir,
        output_dir  = args.output_dir,
        q           = args.q,
        val_ratio   = args.val_ratio,
        test_ratio  = args.test_ratio,
        seed        = args.seed,
        representation = args.representation,
        split_by    = args.split_by,
        limit_subdirs = args.limit_subdirs,
        gt_step_source = args.gt_step_source,
    )
