#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
闭环验证脚本
===========
验证 JSON → 序列 → JSON → STEP 的完整闭环
确保量化精度在可接受范围内，确保还原的 STEP 文件可用

用法:
  # 验证单个文件
  python validate_roundtrip.py --json_file model_001.json

  # 批量验证整个目录
  python validate_roundtrip.py --data_dir ./raw_data --q 10

  # 同时生成还原的 STEP 文件（需要安装 cadquery）
  python validate_roundtrip.py --json_file model_001.json --gen_step
"""

import json
import sys
import os
import glob
import argparse
from pathlib import Path
import sys
print(sys.executable)

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

from cad_sequence import (
    encode_model as encode_model_v1,
    decode_model as decode_model_v1,
    sequence_stats as sequence_stats_v1,
    precision_report,
    roundtrip_error as roundtrip_error_v1,
    DEFAULT_Q,
)
from cad_sequence_v2 import (
    encode_model as encode_model_v2,
    decode_model as decode_model_v2,
    sequence_stats as sequence_stats_v2,
    roundtrip_error as roundtrip_error_v2,
)


def _codec(representation: str):
    if representation == "v2":
        return encode_model_v2, decode_model_v2, sequence_stats_v2, roundtrip_error_v2
    return encode_model_v1, decode_model_v1, sequence_stats_v1, roundtrip_error_v1


def validate_single(json_path: str, q: int = DEFAULT_Q,
                     representation: str = "v1",
                     gen_step: bool = False, output_dir: str = None) -> dict:
    """验证单个 JSON 文件的闭环精度"""

    model_name = Path(json_path).stem

    with open(json_path, 'r', encoding='utf-8') as f:
        raw = json.load(f)

    # 1. 精度报告
    prec = precision_report(raw, q=q)
    encode_model, decode_model, sequence_stats, roundtrip_error = _codec(representation)

    # 2. 闭环误差
    err = roundtrip_error(raw, q=q)

    # 3. 编码解码
    seq = encode_model(raw, q=q)
    stats = sequence_stats(seq) if seq else {}
    restored = decode_model(seq, q=q) if seq else None
    print(seq)
    print(stats)
    print(raw)
    print(restored)

    result = {
        'model': model_name,
        'q': q,
        'representation': representation,
        'n_faces': prec['n_faces'],
        'n_edges': stats.get('n_edges', 0),
        'n_tokens': stats.get('n_tokens', 0),
        'max_error_mm': err.get('max_error', -1),
        'avg_error_mm': err.get('avg_error', -1),
        'worst_face_precision_mm': prec.get('worst_precision_mm', -1),
        'avg_face_precision_mm': prec.get('avg_precision_mm', -1),
        'faces_preserved': err.get('n_orig_faces', 0) == err.get('n_restored_faces', 0),
        'encode_ok': seq is not None,
        'decode_ok': restored is not None,
    }

    # 4. 尝试生成 STEP
    if gen_step and restored:
        try:
            from step_generate_batch import generate_step_from_edges
            if output_dir:
                os.makedirs(output_dir, exist_ok=True)
                step_path = Path(output_dir) / f"{model_name}_roundtrip.step"
            else:
                step_path = Path(json_path).with_name(f"{model_name}_roundtrip.step")

            face_normals = restored.get('face_normals', None)
            success = generate_step_from_edges(restored['all_face_edges'], step_path,
                                               face_normals=face_normals)
            result['step_ok'] = success
        except ImportError:
            result['step_ok'] = 'cadquery_not_installed'
        except Exception as e:
            result['step_ok'] = False
            result['step_error'] = str(e)

    return result


def print_result(r: dict):
    """格式化打印验证结果"""
    status = "✅" if r.get('max_error_mm', 999) < 1.0 else "⚠️" if r.get('max_error_mm', 999) < 5.0 else "❌"

    print(f"\n{status} {r['model']}")
    print(f"   面数: {r['n_faces']}, 边数: {r['n_edges']}, Token数: {r['n_tokens']}")
    print(f"   最大闭环误差: {r['max_error_mm']:.4f} mm")
    print(f"   平均闭环误差: {r['avg_error_mm']:.4f} mm")
    print(f"   最差面精度:   {r['worst_face_precision_mm']:.4f} mm")
    print(f"   面数保持:     {'是' if r['faces_preserved'] else '否'}")
    if 'step_ok' in r:
        step_status = '成功' if r['step_ok'] is True else ('未安装cadquery' if r['step_ok'] == 'cadquery_not_installed' else '失败')
        print(f"   STEP生成:     {step_status}")


def batch_validate(data_dir: str, q: int = DEFAULT_Q,
                   representation: str = "v1",
                   gen_step: bool = False, output_dir: str = None):
    """批量验证"""

    json_files = sorted(glob.glob(os.path.join(data_dir, '*.json')))
    print(f"找到 {len(json_files)} 个 JSON 文件，使用 q={q} ({2**q}级) 量化")
    print("=" * 60)

    results = []
    for json_path in json_files:
        r = validate_single(json_path, q=q, representation=representation,
                            gen_step=gen_step, output_dir=output_dir)
        results.append(r)
        print_result(r)

    # 汇总
    if results:
        ok_count = sum(1 for r in results if r['encode_ok'] and r['decode_ok'])
        max_errors = [r['max_error_mm'] for r in results if r['max_error_mm'] >= 0]
        good_count = sum(1 for e in max_errors if e < 1.0)
        warn_count = sum(1 for e in max_errors if 1.0 <= e < 5.0)
        bad_count = sum(1 for e in max_errors if e >= 5.0)

        print("\n" + "=" * 60)
        print(f"=== 汇总 (q={q}, {2**q}级) ===")
        print(f"  总文件数:        {len(results)}")
        print(f"  编解码成功:      {ok_count}")
        print(f"  精度 < 1mm:      {good_count} ✅")
        print(f"  精度 1~5mm:      {warn_count} ⚠️")
        print(f"  精度 > 5mm:      {bad_count} ❌")

        if max_errors:
            print(f"  最大误差:        {max(max_errors):.4f} mm")
            print(f"  平均误差:        {sum(max_errors)/len(max_errors):.4f} mm")
            print(f"  中位数误差:      {sorted(max_errors)[len(max_errors)//2]:.4f} mm")

        token_counts = [r['n_tokens'] for r in results if r['n_tokens'] > 0]
        if token_counts:
            print(f"\n  Token 统计:")
            print(f"    最小: {min(token_counts)}")
            print(f"    最大: {max(token_counts)}")
            print(f"    平均: {sum(token_counts)/len(token_counts):.0f}")
            print(f"    超过3800: {sum(1 for t in token_counts if t > 3800)}")

        # 保存详细报告
        if output_dir:
            os.makedirs(output_dir, exist_ok=True)
            report_path = os.path.join(output_dir, 'validation_report.json')
            with open(report_path, 'w', encoding='utf-8') as f:
                json.dump(results, f, ensure_ascii=False, indent=2)
            print(f"\n  详细报告 → {report_path}")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='CAD 序列闭环验证')
    parser.add_argument('--json_file', type=str, default=None,
                        help='验证单个 JSON 文件')
    parser.add_argument('--data_dir', type=str, default=None,
                        help='批量验证目录')
    parser.add_argument('--q', type=int, default=10,
                        help='量化位数 (默认: 10)')
    parser.add_argument('--gen_step', action='store_true',
                        help='同时生成还原的 STEP 文件')
    parser.add_argument('--output_dir', type=str, default=None,
                        help='输出目录 (用于 STEP 文件和报告)')

    parser.add_argument('--representation', choices=['v1', 'v2'], default='v1',
                        help='CAD sequence representation to validate')
    args = parser.parse_args()

    if args.json_file:
        r = validate_single(args.json_file, q=args.q,
                            representation=args.representation,
                            gen_step=args.gen_step, output_dir=args.output_dir)
        print_result(r)
    elif args.data_dir:
        batch_validate(args.data_dir, q=args.q,
                       representation=args.representation,
                       gen_step=args.gen_step, output_dir=args.output_dir)
    else:
        print("请指定 --json_file 或 --data_dir")
        parser.print_help()

    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)
