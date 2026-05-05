#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
推理还原脚本
===========
将 Qwen3.5-9B 输出的序列文本还原为 STEP 文件

用法:
  # 从文本文件读取序列
  python inference_to_step.py --seq_file output.txt --output model.step

  # 直接传入序列字符串
  python inference_to_step.py --seq "<ms> <fs> ... <fe> <me>" --output model.step

  # 批量转换
  python inference_to_step.py --seq_dir ./predictions --output_dir ./steps

  # 完整推理流程 (需要安装 transformers + peft)
  python inference_to_step.py --image drawing.png --model_path ./output/cad_qwen35 --output model.step
"""

import json
import sys
import os
import glob
import argparse
from pathlib import Path

from cad_sequence import DEFAULT_Q


def decode_sequence(seq_str: str, q: int = DEFAULT_Q):
    if "<vs>" in seq_str or "<es>" in seq_str:
        from cad_sequence_v2 import decode_model
    else:
        from cad_sequence import decode_model
    return decode_model(seq_str, q=q)


def seq_to_step(seq_str: str, output_path: str, q: int = DEFAULT_Q) -> bool:
    """
    将序列字符串还原为 STEP 文件

    Returns:
        是否成功
    """
    # 1. 序列 → JSON
    raw_json = decode_sequence(seq_str, q=q)
    if raw_json is None:
        print(f"  [错误] 序列解析失败")
        return False

    n_faces = len(raw_json['all_face_edges'])
    n_edges = sum(len(f) for f in raw_json['all_face_edges'])
    print(f"  解析得到 {n_faces} 个面, {n_edges} 条边")

    # 2. JSON → STEP
    try:
        from step_generate_batch import generate_step_from_edges
        face_normals = raw_json.get('face_normals', None)
        success = generate_step_from_edges(raw_json['all_face_edges'], Path(output_path),
                                           face_normals=face_normals)
        return success
    except ImportError:
        print("  [错误] 未安装 cadquery，无法生成 STEP")
        print("  安装方式: pip install cadquery")

        # 退而求其次：保存中间 JSON
        json_path = str(Path(output_path).with_suffix('.json'))
        with open(json_path, 'w', encoding='utf-8') as f:
            json.dump(raw_json, f, ensure_ascii=False, indent=2)
        print(f"  已保存中间 JSON → {json_path}")
        print(f"  可稍后用 step_generate_batch.py 转换")
        return False


def run_inference(image_path: str, model_path: str,
                  base_model: str = "Qwen/Qwen3.5-9B",
                  q: int = DEFAULT_Q) -> str:
    """
    完整推理: 图片 → Qwen3.5-9B → 序列

    Args:
        image_path: 输入图纸路径
        model_path: LoRA adapter 路径
        base_model: 基座模型 HuggingFace ID

    Returns:
        模型输出的序列字符串
    """
    import torch
    from transformers import Qwen3_5ForConditionalGeneration, AutoProcessor
    from peft import PeftModel

    print(f"  加载模型: {base_model}")
    print(f"  LoRA adapter: {model_path}")

    # 加载模型
    base = Qwen3_5ForConditionalGeneration.from_pretrained(
        base_model,
        torch_dtype=torch.bfloat16,
        device_map="auto",
        trust_remote_code=True,
    )
    model = PeftModel.from_pretrained(base, model_path)
    model.eval()

    processor = AutoProcessor.from_pretrained(base_model, trust_remote_code=True)

    # 构建消息
    system_prompt = (
        "你是一个CAD逆向工程助手。输入是一张二维工程图纸，"
        "输出该零件的3D模型面边数据序列。"
        "序列格式：<ms>开始 <fs>面开始 <fp>面参数 <fb>面包围盒 "
        "<ln>直线边 <ac>圆弧边 <fe>面结束 <me>结束。"
        f"坐标为{q}bit量化整数(0-{2**q-1})。"
    )

    messages = [
        {"role": "system", "content": system_prompt},
        {
            "role": "user",
            "content": [
                {"type": "image", "image": image_path},
                {"type": "text", "text": "分析此工程图纸，输出3D模型面边序列。"},
            ],
        },
    ]

    # 推理
    text = processor.apply_chat_template(
        messages, tokenize=True, add_generation_prompt=True,
        return_dict=True, enable_thinking=False, return_tensors="pt"
    )
    inputs = {k: v.to(model.device) for k, v in text.items() if isinstance(v, torch.Tensor)}

    print(f"  推理中...")
    with torch.no_grad():
        output_ids = model.generate(
            **inputs,
            max_new_tokens=4096,
            do_sample=False,
            temperature=1.0,
        )

    # 解码
    generated = output_ids[0][inputs['input_ids'].shape[1]:]
    result = processor.decode(generated, skip_special_tokens=True)
    print(f"  输出长度: {len(result.split())} tokens")

    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='CAD 序列 → STEP 还原')
    parser.add_argument('--seq', type=str, default=None,
                        help='直接传入序列字符串')
    parser.add_argument('--seq_file', type=str, default=None,
                        help='从文本文件读取序列')
    parser.add_argument('--seq_dir', type=str, default=None,
                        help='批量转换目录（每个 .txt 文件一条序列）')
    parser.add_argument('--image', type=str, default=None,
                        help='输入图纸（完整推理模式）')
    parser.add_argument('--model_path', type=str, default=None,
                        help='LoRA adapter 路径（完整推理模式）')
    parser.add_argument('--base_model', type=str, default='Qwen/Qwen3.5-9B',
                        help='基座模型 (默认: Qwen/Qwen3.5-9B)')
    parser.add_argument('--output', type=str, default='output.step',
                        help='输出 STEP 文件路径')
    parser.add_argument('--output_dir', type=str, default=None,
                        help='批量输出目录')
    parser.add_argument('--q', type=int, default=10,
                        help='量化位数 (默认: 10)')

    args = parser.parse_args()

    if args.image and args.model_path:
        # 完整推理模式
        seq_str = run_inference(args.image, args.model_path,
                                args.base_model, args.q)
        print(f"\n模型输出序列:\n{seq_str[:200]}...\n")
        success = seq_to_step(seq_str, args.output, q=args.q)
        sys.exit(0 if success else 1)

    elif args.seq:
        success = seq_to_step(args.seq, args.output, q=args.q)
        sys.exit(0 if success else 1)

    elif args.seq_file:
        with open(args.seq_file, 'r', encoding='utf-8') as f:
            seq_str = f.read().strip()
        success = seq_to_step(seq_str, args.output, q=args.q)
        sys.exit(0 if success else 1)

    elif args.seq_dir and args.output_dir:
        os.makedirs(args.output_dir, exist_ok=True)
        txt_files = sorted(glob.glob(os.path.join(args.seq_dir, '*.txt')))
        print(f"找到 {len(txt_files)} 个序列文件")
        ok, fail = 0, 0
        for txt_path in txt_files:
            name = Path(txt_path).stem
            print(f"\n处理: {name}")
            with open(txt_path, 'r', encoding='utf-8') as f:
                seq_str = f.read().strip()
            step_path = os.path.join(args.output_dir, f"{name}.step")
            if seq_to_step(seq_str, step_path, q=args.q):
                ok += 1
            else:
                fail += 1
        print(f"\n完成: 成功 {ok}, 失败 {fail}")

    else:
        parser.print_help()
