#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
os.environ["TORCHDYNAMO_DISABLE"]     = "1"
os.environ["UNSLOTH_COMPILE_DISABLE"] = "1"

import sys
import argparse
import json
import torch
from pathlib import Path

# ============================================================
# 配置
# ============================================================
BASE_MODEL   = "/home/yyq/models/Qwen3.5-9B"
ADAPTER_PATH = "/home/yyq/LLaMA-Factory/saves/Qwen3.5-9B/cad_coder_v3/checkpoint-1600"
MAX_SEQ_LEN  = 5120
MAX_PIXELS   = 1024 * 1440

# 与 build_dataset.py 中 SYSTEM_PROMPT 完全一致（英文，训练时使用的版本）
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
    "Task: Reconstruct a fully closed, editable 3D BRep model from the drawing.\n\n"
    "Output Format STRICT RULES (No plain text, topology-explicit BRep sequence ONLY):\n"
    "- <ms>/<me>: model start/end.\n"
    "- <vs>/<ve>: global vertex table; each <v> is '<v> vid x y z'.\n"
    "- <es>/<ee>: global edge table; line edge is '<e> eid <ln> v1 v2'.\n"
    "- Arc edge is '<e> eid <ac> v1 xm ym zm v2'.\n"
    "- <fs>/<fe>: face start/end; each face contains '<fn> nx ny nz <loop> signed_edge_ids'.\n"
    "- Signed edge ids use +eid or -eid to encode loop orientation.\n"
    "- Coordinates and normals are 14-bit integers in [0, 16383]."
)

# 与 build_dataset.py 训练时一致：去掉 <image> 文本标记，图片通过 content 独立传入
USER_PROMPT = "Extract the geometry and output the complete 3D BRep sequence."

# 特殊 token 列表，必须与训练时完全一致
SPECIAL_TOKENS = [
    "<ms>", "<me>", "<vs>", "<ve>", "<v>", "<es>", "<ee>", "<e>",
    "<fs>", "<fe>", "<fn>", "<loop>", "<ln>", "<ac>",
]

IMAGE_EXTENSIONS = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}
DEFAULT_REPRESENTATION = os.environ.get("CAD_REPRESENTATION", "v1")


def _system_prompt_for_representation(representation: str) -> str:
    return SYSTEM_PROMPT_V2 if representation == "v2" else SYSTEM_PROMPT


# ============================================================
# 加载模型
# ============================================================
def load_model():
    import unsloth
    from unsloth import FastModel

    print("📦 加载模型...")
    model, processor = FastModel.from_pretrained(
        model_name     = ADAPTER_PATH,
        max_seq_length = MAX_SEQ_LEN,
        load_in_4bit   = False,
        load_in_16bit  = True,
        device_map     = {"": 0},
    )
    FastModel.for_inference(model)

    # unsloth 内部从基座模型重建 tokenizer，不读 tokenizer_config.json 里的
    # additional_special_tokens，导致每次都显示"新增 7 个"。
    # 正确判断方式：对比 embedding 实际行数 vs 注册后词表大小，
    # 只有词表超出 embedding 表时才真正需要 resize。
    current_emb_size = model.get_input_embeddings().weight.shape[0]
    processor.tokenizer.add_special_tokens(
        {"additional_special_tokens": SPECIAL_TOKENS}
    )
    new_vocab_size = len(processor.tokenizer)

    if new_vocab_size > current_emb_size:
        model.resize_token_embeddings(new_vocab_size)
        print(f"  ⚠️  embedding resize: {current_emb_size} → {new_vocab_size}")
    else:
        print(f"  ✅ 特殊 token 已就绪，embedding 大小: {current_emb_size}")

    # 验证每个特殊 token 都映射为单一 id
    all_ok = True
    for tok in SPECIAL_TOKENS:
        ids = processor.tokenizer.encode(tok, add_special_tokens=False)
        status = "✅" if len(ids) == 1 else "❌"
        print(f"  {status} {tok} → {ids}")
        if len(ids) != 1:
            all_ok = False
    if not all_ok:
        raise RuntimeError("部分特殊 token 映射异常，请检查 tokenizer 配置")

    processor.tokenizer.eos_token = "<|im_end|>"
    if hasattr(processor, "image_processor"):
        processor.image_processor.max_pixels = MAX_PIXELS
        processor.image_processor.min_pixels = 4 * 28 * 28

    print("✅ 模型加载完成")
    return model, processor


# ============================================================
# 单张推理
# ============================================================
def infer_one(image_path: str, model, processor, representation: str | None = None) -> str:
    from PIL import Image

    representation = representation or DEFAULT_REPRESENTATION
    image = Image.open(image_path).convert("RGB")

    # 与训练时 build_dataset.py 的消息结构完全一致：
    #   - system 文本
    #   - user: image content + 纯文本 prompt（不含 <image> 标记）
    messages = [
        {
            "role": "system",
            "content": [{"type": "text", "text": _system_prompt_for_representation(representation)}],
        },
        {
            "role": "user",
            "content": [
                {"type": "image", "image": image_path},
                {"type": "text",  "text": USER_PROMPT},  # FIX: 不含 <image> 文本标记
            ],
        },
    ]

    text = processor.apply_chat_template(
        messages,
        tokenize=False,
        add_generation_prompt=True,
        enable_thinking=False,
    )
    inputs = processor(text=text, images=[image], return_tensors="pt")

    device = next(model.parameters()).device
    inputs = {
        k: (v.to(device=device, dtype=torch.bfloat16)
            if isinstance(v, torch.Tensor) and v.is_floating_point()
            else v.to(device=device) if isinstance(v, torch.Tensor)
            else v)
        for k, v in inputs.items()
    }

    with torch.no_grad():
        output_ids = model.generate(
            **inputs,
            max_new_tokens     = 5120,
            do_sample          = False,
            temperature        = 1.0,
            repetition_penalty = 1.1,
            eos_token_id       = processor.tokenizer.eos_token_id,
            pad_token_id       = processor.tokenizer.pad_token_id or 0,
        )

    input_len = inputs["input_ids"].shape[1]
    # FIX: skip_special_tokens=False，保留 <ms> <fs> <fn> <ln> <ac> <fe> <me> 等结构 token
    # 仅手动过滤掉对话框架 token（<|im_start|> / <|im_end|>）
    raw_output = processor.tokenizer.decode(
        output_ids[0][input_len:], skip_special_tokens=False
    ).strip()

    # 去掉末尾可能出现的 <|im_end|> 等对话框架 token
    for stop_tok in ["<|im_end|>", "<|endoftext|>"]:
        if raw_output.endswith(stop_tok):
            raw_output = raw_output[: -len(stop_tok)].strip()

    return raw_output


# ============================================================
# 序列 → STEP
# ============================================================
def seq_to_step(seq: str, output_path: str, q: int = 14) -> bool:
    try:
        sys.path.insert(0, str(Path(__file__).parent))
        if "<vs>" in seq or "<es>" in seq:
            from cad_sequence_v2 import decode_model
        else:
            from cad_sequence import decode_model
        from step_generate_batch import generate_step_from_edges

        raw = decode_model(seq, q=q)
        if raw is None:
            print("  ⚠️  序列解析失败（未找到有效的面/边数据）")
            return False

        n_faces = len(raw["all_face_edges"])
        n_edges = sum(len(f) for f in raw["all_face_edges"])
        print(f"  解析: {n_faces} 面, {n_edges} 边")

        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        return generate_step_from_edges(
            raw["all_face_edges"], Path(output_path),
            face_normals=raw.get("face_normals"),
        )
    except ImportError as e:
        print(f"  ⚠️  缺少依赖: {e}")
        return False
    except Exception as e:
        print(f"  ⚠️  异常: {e}")
        return False


# ============================================================
# 主流程
# ============================================================
def main():
    parser = argparse.ArgumentParser(description="幕墙 CAD 图纸推理 → STEP")
    parser.add_argument("--image",       type=str, default=None,  help="单张图纸路径")
    parser.add_argument("--img_dir",     type=str, default=None,  help="批量图纸目录")
    parser.add_argument("--output",      type=str, default=None,  help="单张输出 STEP 路径")
    parser.add_argument("--output_dir",  type=str, default=None,  help="批量输出目录")
    parser.add_argument("--save_seq",    action="store_true",      help="同时保存原始序列文本")
    parser.add_argument("--q",           type=int, default=14,    help="量化位数，须与训练一致 (默认: 14)")
    parser.add_argument("--representation", choices=["v1", "v2"], default=DEFAULT_REPRESENTATION,
                        help="Sequence representation used by the adapter.")
    args = parser.parse_args()

    if not args.image and not args.img_dir:
        parser.print_help()
        return

    model, processor = load_model()

    # ------ 单张模式 ------
    if args.image:
        print(f"\n📄 推理: {args.image}")
        try:
            seq = infer_one(args.image, model, processor, representation=args.representation)
            print(f"\n--- 序列（前300字符）---\n{seq[:300]}\n")
            if args.save_seq:
                sp = (args.output or args.image).rsplit(".", 1)[0] + "_seq.txt"
                Path(sp).write_text(seq, encoding="utf-8")
                print(f"  序列 → {sp}")
            if args.output:
                ok = seq_to_step(seq, args.output, q=args.q)
                if ok:
                    print(f"  STEP → {args.output}")
                else:
                    print(f"  ❌ STEP 生成失败")
        except Exception as e:
            print(f"❌ 推理失败: {e}")
            raise

    # ------ 批量模式 ------
    elif args.img_dir:
        img_dir    = Path(args.img_dir)
        output_dir = Path(args.output_dir) if args.output_dir else img_dir / "results"
        output_dir.mkdir(parents=True, exist_ok=True)

        images = sorted(p for p in img_dir.rglob("*")
                        if p.is_file() and p.suffix.lower() in IMAGE_EXTENSIONS)
        print(f"\n找到 {len(images)} 张图纸 → {output_dir}")

        ok_count = fail_count = 0
        results = []

        for idx, img_path in enumerate(images, 1):
            rel = img_path.relative_to(img_dir)
            print(f"\n[{idx}/{len(images)}] {rel}")
            try:
                seq = infer_one(str(img_path), model, processor, representation=args.representation)

                if args.save_seq:
                    sp = output_dir / rel.parent / (img_path.stem + "_seq.txt")
                    sp.parent.mkdir(parents=True, exist_ok=True)
                    sp.write_text(seq, encoding="utf-8")

                step_path = output_dir / rel.parent / (img_path.stem + ".step")
                step_path.parent.mkdir(parents=True, exist_ok=True)
                ok = seq_to_step(seq, str(step_path), q=args.q)
                results.append({"image": str(rel), "ok": ok})
                if ok:
                    ok_count += 1
                    print(f"  ✅ → {step_path.name}")
                else:
                    fail_count += 1
                    print(f"  ❌ STEP 生成失败")
            except Exception as e:
                fail_count += 1
                print(f"  ❌ {e}")
                results.append({"image": str(rel), "ok": False, "error": str(e)})

        report_path = output_dir / "report.json"
        report_path.write_text(json.dumps(results, ensure_ascii=False, indent=2))
        print(f"\n完成: ✅ {ok_count} / ❌ {fail_count} / 共 {len(images)}")
        print(f"报告 → {report_path}")


if __name__ == "__main__":
    main()
