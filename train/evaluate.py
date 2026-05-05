#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
evaluate.py
===========
对 test.json 中的每条样本进行推理，评估预测序列与 GT 序列的误差，
并将生成的 STEP 文件写入指定目录。

输出目录结构（与样本 id 对应）:
  id = "0022__json_000410"
  → /home/yyq/.../stepgenerated/0022/json_000410.step

用法:
  python evaluate.py
  python evaluate.py --test_json /path/to/test.json --q 14
  python evaluate.py --limit 10              # 仅评估前10条（调试）
  python evaluate.py --skip_step             # 跳过STEP生成，只看序列指标
  python evaluate.py --save_seq              # 额外保存每条预测序列文本
"""

import os
os.environ["TORCHDYNAMO_DISABLE"]     = "1"
os.environ["UNSLOTH_COMPILE_DISABLE"] = "1"

import sys
import json
import math
import argparse
import numpy as np
from pathlib import Path
from datetime import datetime

# ============================================================
# 配置（可通过 CLI 参数覆盖）
# ============================================================
ADAPTER_PATH  = "/home/yyq/LLaMA-Factory/saves/Qwen3.5-9B/cad_coder_v3/checkpoint-1600"
TEST_JSON     = "/home/yyq/LLaMA-Factory/data/my_cad_data/dataset/test.json"
STEP_OUT_DIR  = "/home/yyq/LLaMA-Factory/data/my_cad_data/stepgenerated"
REPORT_PATH   = "/home/yyq/LLaMA-Factory/data/my_cad_data/eval_report.json"
Q_BITS        = 14
MAX_SEQ_LEN   = 5120
MAX_PIXELS    = 1024 * 1440

# 与 build_dataset.py / inference.py 完全一致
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
USER_PROMPT = "Extract the geometry and output the complete 3D BRep sequence."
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
SPECIAL_TOKENS = [
    "<ms>", "<me>", "<vs>", "<ve>", "<v>", "<es>", "<ee>", "<e>",
    "<fs>", "<fe>", "<fn>", "<loop>", "<ln>", "<ac>",
]


def _system_prompt_for_representation(representation: str) -> str:
    return SYSTEM_PROMPT_V2 if representation == "v2" else SYSTEM_PROMPT


def _decode_sequence(seq: str, q: int, representation: str = "auto"):
    if representation == "v2" or (representation == "auto" and ("<vs>" in seq or "<es>" in seq)):
        from cad_sequence_v2 import decode_model
    else:
        from cad_sequence import decode_model
    return decode_model(seq, q=q)


# ============================================================
# 工具：sample id → STEP 输出路径
# ============================================================
def id_to_step_path(sample_id: str, out_root: str) -> Path:
    """
    "0022__json_000410" → <out_root>/0022/json_000410.step
    无 __ 分隔时直接放到根目录
    """
    if "__" in sample_id:
        folder, stem = sample_id.split("__", 1)
    else:
        folder, stem = "", sample_id
    base = Path(out_root) / folder if folder else Path(out_root)
    base.mkdir(parents=True, exist_ok=True)
    return base / f"{stem}.step"


def id_to_existing_step_path(sample_id: str, root: str | None) -> str | None:
    if not root:
        return None
    if "__" in sample_id:
        folder, stem = sample_id.split("__", 1)
        path = Path(root) / folder / f"{stem}.step"
    else:
        path = Path(root) / f"{sample_id}.step"
    return str(path) if path.exists() else None


# ============================================================
# 几何评估
# ============================================================
def _vec_angle_deg(a, b):
    """两向量夹角（度），自动处理零向量"""
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-12 or nb < 1e-12:
        return 0.0
    cos = float(np.dot(a / na, b / nb))
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def _match_faces(pred_normals, gt_normals):
    """
    法线最近邻贪心匹配。
    同一面法线可能朝相反方向，取 angle 与 180-angle 的最小值。
    返回 [(pred_idx, gt_idx, angle_deg), ...]
    """
    used = set()
    pairs = []
    for gi, gn in enumerate(gt_normals):
        if gn is None:
            continue
        best_angle, best_pi = float("inf"), -1
        for pi, pn in enumerate(pred_normals):
            if pi in used or pn is None:
                continue
            a = _vec_angle_deg(pn, gn)
            a = min(a, 180.0 - a)   # 法线方向不分正反
            if a < best_angle:
                best_angle, best_pi = a, pi
        if best_pi >= 0:
            pairs.append((best_pi, gi, best_angle))
            used.add(best_pi)
    return pairs


def evaluate_geometry(pred_raw, gt_raw):
    """
    计算几何误差指标。
    返回 dict，所有距离单位 mm，角度单位度。
    """
    pred_faces   = pred_raw["all_face_edges"]
    gt_faces     = gt_raw["all_face_edges"]
    pred_normals = pred_raw.get("face_normals", [None] * len(pred_faces))
    gt_normals   = gt_raw.get("face_normals",  [None] * len(gt_faces))

    n_pred = len(pred_faces)
    n_gt   = len(gt_faces)
    pred_edges_total = sum(len(f) for f in pred_faces)
    gt_edges_total   = sum(len(f) for f in gt_faces)

    # 面匹配
    pairs = _match_faces(pred_normals, gt_normals)
    n_matched = len(pairs)
    normal_angles = [a for _, _, a in pairs]

    # 匹配面内坐标误差：对每对面，GT 每个端点找最近预测端点
    coord_errors = []
    for pi, gi, _ in pairs:
        def _pts(edges):
            pts = []
            for e in edges:
                pts.append(e["p1"])
                pts.append(e["p2"])
                if "pm" in e:
                    pts.append(e["pm"])
            return np.array(pts, dtype=np.float64) if pts else None

        pp = _pts(pred_faces[pi])
        gp = _pts(gt_faces[gi])
        if pp is None or gp is None:
            continue
        for pt in gp:
            coord_errors.append(float(np.linalg.norm(pp - pt, axis=1).min()))

    def _stats(lst):
        if not lst:
            return {"mean": None, "max": None, "rmse": None, "n": 0}
        return {
            "mean": round(sum(lst) / len(lst), 4),
            "max":  round(max(lst), 4),
            "rmse": round(math.sqrt(sum(v**2 for v in lst) / len(lst)), 4),
            "n":    len(lst),
        }

    return {
        "n_pred_faces":    n_pred,
        "n_gt_faces":      n_gt,
        "n_matched_faces": n_matched,
        "face_match_rate": round(n_matched / n_gt, 4) if n_gt else 0,
        "pred_edges":      pred_edges_total,
        "gt_edges":        gt_edges_total,
        "coord_err_mm":    _stats(coord_errors),
        "normal_angle_deg": {
            "mean": round(sum(normal_angles) / len(normal_angles), 4) if normal_angles else None,
            "max":  round(max(normal_angles), 4) if normal_angles else None,
            "n":    len(normal_angles),
        },
    }


# ============================================================
# 模型加载
# ============================================================
def load_model(adapter_path):
    import unsloth
    from unsloth import FastModel

    print("📦 加载模型...")
    model, processor = FastModel.from_pretrained(
        model_name     = adapter_path,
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

    # 验证每个特殊 token 是否为单一 id
    all_ok = True
    for tok in SPECIAL_TOKENS:
        ids = processor.tokenizer.encode(tok, add_special_tokens=False)
        if len(ids) != 1:
            print(f"  ❌ {tok} → {ids}（多个 id，tokenizer 异常）")
            all_ok = False
    if all_ok:
        print(f"  ✅ 全部 {len(SPECIAL_TOKENS)} 个特殊 token 映射正常")

    processor.tokenizer.eos_token = "<|im_end|>"
    if hasattr(processor, "image_processor"):
        processor.image_processor.max_pixels = MAX_PIXELS
        processor.image_processor.min_pixels = 4 * 28 * 28

    print("✅ 模型就绪")
    return model, processor


# ============================================================
# 单张推理
# ============================================================
def infer_one(image_path, model, processor, representation: str = "v1"):
    import torch
    from PIL import Image

    image = Image.open(image_path).convert("RGB")
    messages = [
        {"role": "system", "content": [{"type": "text", "text": _system_prompt_for_representation(representation)}]},
        {"role": "user",   "content": [
            {"type": "image", "image": image_path},
            {"type": "text",  "text": USER_PROMPT},
        ]},
    ]
    text = processor.apply_chat_template(
        messages, tokenize=False,
        add_generation_prompt=True, enable_thinking=False,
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
            max_new_tokens     = 4096,
            do_sample          = False,
            temperature        = 1.0,
            repetition_penalty = 1.1,
            eos_token_id       = processor.tokenizer.eos_token_id,
            pad_token_id       = processor.tokenizer.pad_token_id or 0,
        )
    input_len = inputs["input_ids"].shape[1]
    raw = processor.tokenizer.decode(
        output_ids[0][input_len:], skip_special_tokens=False
    ).strip()
    for stop in ["<|im_end|>", "<|endoftext|>"]:
        if raw.endswith(stop):
            raw = raw[: -len(stop)].strip()
    return raw


# ============================================================
# 主流程
# ============================================================
def main():
    parser = argparse.ArgumentParser(description="CAD 推理评估")
    parser.add_argument("--adapter",   default=ADAPTER_PATH,  help="LoRA adapter 路径")
    parser.add_argument("--test_json", default=TEST_JSON,     help="测试集 JSON 路径")
    parser.add_argument("--step_dir",  default=STEP_OUT_DIR,  help="STEP 输出根目录")
    parser.add_argument("--report",    default=REPORT_PATH,   help="评估报告路径")
    parser.add_argument("--q",         type=int, default=Q_BITS, help="量化位数 (默认: 14)")
    parser.add_argument("--limit",     type=int, default=None,   help="仅评估前 N 条（调试用）")
    parser.add_argument("--skip_step", action="store_true",      help="跳过 STEP 生成")
    parser.add_argument("--save_seq",  action="store_true",      help="同时保存预测序列文本")
    parser.add_argument("--representation", choices=["auto", "v1", "v2"], default="auto",
                        help="Sequence representation for inference/evaluation.")
    parser.add_argument("--gt_step_dir", default=None,
                        help="Canonical GT STEP root generated from normalized JSON.")
    parser.add_argument("--gt_step_source", default="canonical_from_normalized_json",
                        help="Metadata label for GT STEP coordinate source.")
    args = parser.parse_args()

    # ---- 读测试集 ----
    print(f"📂 测试集: {args.test_json}")
    with open(args.test_json, "r", encoding="utf-8") as f:
        test_data = json.load(f)
    if args.limit:
        test_data = test_data[: args.limit]
    print(f"   共 {len(test_data)} 条样本\n")

    # ---- 加载模型 ----
    model, processor = load_model(args.adapter)

    # ---- 加载 cad_sequence & step_generate ----
    sys.path.insert(0, str(Path(__file__).parent))
    gen_step = None
    if not args.skip_step:
        try:
            from step_generate_batch import generate_step_from_edges
            gen_step = generate_step_from_edges
            print("✅ cadquery 可用，将生成 STEP 文件\n")
        except ImportError:
            print("⚠️  cadquery 未安装，跳过 STEP 生成\n")

    # ---- 逐条推理 ----
    all_results = []
    cnt = {"parse_ok": 0, "parse_fail": 0, "step_ok": 0, "step_fail": 0}
    agg = {"face_match": [], "coord_rmse": [], "normal_deg": []}

    for idx, item in enumerate(test_data):
        sample_id  = item["id"]
        image_path = item["image"]
        # GT 序列：conversations 里 gpt 那条
        gt_seq = next(
            c["value"] for c in item["conversations"] if c["from"] in ("gpt", "assistant")
        )

        print(f"[{idx+1}/{len(test_data)}] {sample_id}")

        rec = {
            "id":         sample_id,
            "image":      image_path,
            "representation": item.get("representation", args.representation),
            "parse_pred": False,
            "step_saved": False,
            "step_path":  None,
            "gt_step_path": id_to_existing_step_path(sample_id, args.gt_step_dir),
            "gt_step_source": args.gt_step_source if args.gt_step_dir else None,
            "metrics":    None,
            "error":      None,
        }

        # ---- 推理 ----
        try:
            sample_representation = (
                item.get("representation", "v1")
                if args.representation == "auto"
                else args.representation
            )
            rec["representation"] = sample_representation
            pred_seq = infer_one(image_path, model, processor, representation=sample_representation)
        except Exception as e:
            rec["error"] = f"infer_failed: {e}"
            print(f"  ❌ 推理失败: {e}\n")
            cnt["parse_fail"] += 1
            all_results.append(rec)
            continue

        # 保存序列文本
        if args.save_seq:
            sp = id_to_step_path(sample_id, args.step_dir).with_suffix(".txt")
            sp.write_text(pred_seq, encoding="utf-8")

        # ---- 解析预测序列 ----
        pred_decode_representation = args.representation if args.representation != "auto" else "auto"
        pred_raw = _decode_sequence(pred_seq, q=args.q, representation=pred_decode_representation)
        if pred_raw is None:
            rec["error"] = "decode_pred_failed"
            print(f"  ❌ 预测序列解析失败（前100字符: {pred_seq[:100]!r}）\n")
            cnt["parse_fail"] += 1
            all_results.append(rec)
            continue

        rec["parse_pred"] = True
        cnt["parse_ok"] += 1

        n_pf = len(pred_raw["all_face_edges"])
        n_pe = sum(len(f) for f in pred_raw["all_face_edges"])
        print(f"  预测: {n_pf} 面 / {n_pe} 边")

        # ---- 解析 GT 并评估 ----
        gt_representation = item.get("representation", args.representation)
        gt_raw = _decode_sequence(gt_seq, q=args.q, representation=gt_representation)
        if gt_raw is None:
            print(f"  ⚠️  GT 解析失败，跳过几何评估")
        else:
            m = evaluate_geometry(pred_raw, gt_raw)
            rec["metrics"] = m
            print(
                f"  GT:  {m['n_gt_faces']} 面 / {m['gt_edges']} 边  "
                f"匹配: {m['n_matched_faces']}/{m['n_gt_faces']} ({m['face_match_rate']:.0%})"
            )
            rmse = m["coord_err_mm"]["rmse"]
            ndeg = m["normal_angle_deg"]["mean"]
            print(
                f"  坐标RMSE: {rmse} mm  "
                f"法线角度: {ndeg}°"
            )
            agg["face_match"].append(m["face_match_rate"])
            if rmse is not None: agg["coord_rmse"].append(rmse)
            if ndeg is not None: agg["normal_deg"].append(ndeg)

        # ---- 生成 STEP ----
        if gen_step is not None:
            step_path = id_to_step_path(sample_id, args.step_dir)
            try:
                ok = gen_step(
                    pred_raw["all_face_edges"],
                    step_path,
                    face_normals=pred_raw.get("face_normals"),
                )
                rec["step_saved"] = ok
                rec["step_path"]  = str(step_path)
                if ok:
                    cnt["step_ok"] += 1
                    print(f"  ✅ STEP → {step_path}")
                else:
                    cnt["step_fail"] += 1
                    print(f"  ❌ STEP 生成失败")
            except Exception as e:
                cnt["step_fail"] += 1
                rec["error"] = f"step_error: {e}"
                print(f"  ❌ STEP 异常: {e}")

        print()
        all_results.append(rec)

    # ============================================================
    # 汇总报告
    # ============================================================
    def _avg(lst):
        return round(sum(lst) / len(lst), 4) if lst else None

    n = len(test_data)
    summary = {
        "timestamp":            datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "adapter":              args.adapter,
        "representation":       args.representation,
        "gt_step_dir":          args.gt_step_dir,
        "gt_step_source":       args.gt_step_source if args.gt_step_dir else None,
        "q_bits":               args.q,
        "total_samples":        n,
        "parse_ok":             cnt["parse_ok"],
        "parse_fail":           cnt["parse_fail"],
        "parse_rate":           round(cnt["parse_ok"] / n, 4) if n else 0,
        "step_ok":              cnt["step_ok"],
        "step_fail":            cnt["step_fail"],
        "avg_face_match_rate":  _avg(agg["face_match"]),
        "avg_coord_rmse_mm":    _avg(agg["coord_rmse"]),
        "avg_normal_angle_deg": _avg(agg["normal_deg"]),
    }

    report = {"summary": summary, "details": all_results}
    Path(args.report).parent.mkdir(parents=True, exist_ok=True)
    with open(args.report, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)

    print("=" * 60)
    print("📊 评估汇总")
    print(f"   总样本:        {n}")
    print(f"   序列解析成功:  {cnt['parse_ok']} ({summary['parse_rate']:.1%})")
    print(f"   STEP 生成成功: {cnt['step_ok']}")
    print(f"   平均面匹配率:  {summary['avg_face_match_rate']}")
    print(f"   平均坐标RMSE:  {summary['avg_coord_rmse_mm']} mm")
    print(f"   平均法线角度:  {summary['avg_normal_angle_deg']} °")
    print(f"   报告路径:      {args.report}")
    print("=" * 60)


if __name__ == "__main__":
    main()
