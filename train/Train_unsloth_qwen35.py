#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import sys
sys.stdout.reconfigure(line_buffering=True)

import unsloth
import os
os.environ["HF_ENDPOINT"] = "https://hf-mirror.com"
os.environ["UNSLOTH_COMPILE_DISABLE"] = "1"
os.environ["UNSLOTH_DISABLE_FAST_GENERATION"] = "1"
os.environ["PYTORCH_CUDA_ALLOC_CONF"] = "expandable_segments:True"

import json
import torch
import torch.nn.functional as F
from PIL import Image
from pathlib import Path
from datasets import Dataset
from transformers import Trainer
from transformers import TrainingArguments
from transformers import TrainerCallback
from transformers.trainer_utils import get_last_checkpoint
from torch.nn.utils.rnn import pad_sequence
from unsloth import FastModel

# ============================================================
# 配置
# ============================================================
MODEL_NAME  = "/home/yyq/models/Qwen3.5-9B"
DATASET_DIR = "/home/yyq/LLaMA-Factory/data/my_cad_data/dataset"
TRAIN_JSON  = os.path.join(DATASET_DIR, "train.json")
VAL_JSON    = os.path.join(DATASET_DIR, "val.json")
OUTPUT_DIR  = "/home/yyq/LLaMA-Factory/saves/Qwen3.5-9B/cad_coder_v3"
MAX_SEQ_LEN = 5120
MAX_PIXELS  = 1024 * 1440

# ============================================================
# 1. 加载模型
# ============================================================
print("📦 加载模型...")
model, processor = FastModel.from_pretrained(
    model_name      = MODEL_NAME,
    max_seq_length  = MAX_SEQ_LEN,
    load_in_4bit    = False,
    load_in_16bit   = True,
    full_finetuning = False,
    device_map      = "auto",
)
processor.tokenizer.eos_token = "<|im_end|>"
if hasattr(processor, "image_processor"):
    processor.image_processor.max_pixels = MAX_PIXELS
    processor.image_processor.min_pixels = 4 * 28 * 28

# ============================================================
# 2. 配置 LoRA
# ============================================================
print("🔧 配置 LoRA...")
model = FastModel.get_peft_model(
    model,
    finetune_vision_layers     = True,
    finetune_language_layers   = True,
    finetune_attention_modules = True,
    finetune_mlp_modules       = True,
    r            = 8,
    lora_alpha   = 16,
    lora_dropout = 0,
    bias         = "none",
    use_rslora   = True,
    random_state = 42,
)

# ============================================================
# 2.5 注册特殊 token
# ============================================================
print("📝 注册特殊 token...")
special_tokens = [
    "<ms>", "<me>", "<vs>", "<ve>", "<v>", "<es>", "<ee>", "<e>",
    "<fs>", "<fe>", "<fn>", "<loop>", "<ln>", "<ac>",
]
n_added = processor.tokenizer.add_special_tokens(
    {"additional_special_tokens": special_tokens}
)
if n_added > 0:
    model.resize_token_embeddings(len(processor.tokenizer))
    print(f"  ✅ 新增 {n_added} 个 token，词表扩展到 {len(processor.tokenizer)}")
else:
    print("  ℹ️  特殊 token 已存在，无需扩展")

for tok in special_tokens:
    ids = processor.tokenizer.encode(tok, add_special_tokens=False)
    status = "✅" if len(ids) == 1 else "❌"
    print(f"  {status} {tok} → {ids}")

# ============================================================
# 预计算 assistant marker 的 token ids
# ============================================================
ASSISTANT_MARKER_IDS = processor.tokenizer.encode(
    "<|im_start|>assistant\n", add_special_tokens=False
)
print(f"📌 Assistant marker ids: {ASSISTANT_MARKER_IDS} (len={len(ASSISTANT_MARKER_IDS)})")


def _find_assistant_start(input_ids_list: list, marker_ids: list) -> int:
    marker_len = len(marker_ids)
    last_pos = -1
    for i in range(len(input_ids_list) - marker_len + 1):
        if input_ids_list[i:i + marker_len] == marker_ids:
            last_pos = i + marker_len
    return last_pos


# ============================================================
# 3. 加载数据集
# ============================================================
def _process_one(item):
    try:
        img_path = item["image"]
        if not os.path.exists(img_path):
            return None

        convs       = item.get("conversations", [])
        system_text = item.get("system", "")
        if not system_text:
            s = next((c for c in convs if c["from"] == "system"), None)
            if s: system_text = s["value"]

        human  = next(c for c in convs if c["from"] in ["human", "user"])
        gpt    = next(c for c in convs if c["from"] in ["gpt", "assistant"])
        prompt = human["value"].replace("<image>", "").strip()
        output = gpt["value"].strip()

        image = Image.open(img_path).convert("RGB")

        full_messages = []
        if system_text:
            full_messages.append({
                "role": "system",
                "content": [{"type": "text", "text": system_text}]
            })
        full_messages += [
            {"role": "user", "content": [
                {"type": "image", "image": img_path},
                {"type": "text",  "text": prompt},
            ]},
            {"role": "assistant", "content": [
                {"type": "text", "text": output},
            ]},
        ]

        full_text = processor.apply_chat_template(
            full_messages, tokenize=False,
            add_generation_prompt=False, enable_thinking=False,
        )
        full_enc = processor(
            text=full_text, images=[image],
            return_tensors="pt", max_length=MAX_SEQ_LEN, truncation=True,
        )

        input_ids = full_enc["input_ids"][0]
        prompt_len = _find_assistant_start(input_ids.tolist(), ASSISTANT_MARKER_IDS)
        if prompt_len <= 0:
            return None

        labels = input_ids.clone()
        labels[:prompt_len] = -100

        result = {"input_ids": input_ids, "labels": labels}
        if "pixel_values" in full_enc:
            result["pixel_values"] = full_enc["pixel_values"]
        if "image_grid_thw" in full_enc:
            result["image_grid_thw"] = full_enc["image_grid_thw"]
        return result

    except Exception:
        return None


class ListDataset(torch.utils.data.Dataset):
    def __init__(self, data_list):
        self.data = data_list
    def __len__(self):
        return len(self.data)
    def __getitem__(self, idx):
        return self.data[idx]


def load_cad_dataset(json_path: str, num_workers: int = 8):
    from concurrent.futures import ThreadPoolExecutor
    from tqdm import tqdm

    print(f"📂 加载: {json_path}  (workers={num_workers})")
    with open(json_path, "r", encoding="utf-8") as f:
        raw_data = json.load(f)

    with ThreadPoolExecutor(max_workers=num_workers) as executor:
        futures = list(tqdm(
            executor.map(_process_one, raw_data),
            total=len(raw_data), desc="  预处理", ncols=80,
        ))
    results = [r for r in futures if r is not None]
    skipped = len(raw_data) - len(results)
    print(f"  ✅ {len(results)} 条，跳过 {skipped} 条")
    truncated = sum(1 for r in results if r["input_ids"].shape[0] >= MAX_SEQ_LEN - 1)
    print(f"  ✂️ 被截断: {truncated}/{len(results)} ({100*truncated/len(results):.1f}%)")

    for i, r in enumerate(results[:3]):
        total = r["input_ids"].shape[0]
        n_masked = (r["labels"] == -100).sum().item()
        n_active = total - n_masked
        print(f"  📏 样本[{i}]: total={total}, prompt(masked)={n_masked}, "
              f"assistant(active)={n_active}")

    return ListDataset(results)


train_dataset = load_cad_dataset(TRAIN_JSON, num_workers=8)
eval_dataset  = load_cad_dataset(VAL_JSON,   num_workers=4)
print(f"📊 训练: {len(train_dataset)} | 验证: {len(eval_dataset)}")

# ============================================================
# 4. DataCollator
# ============================================================
class CADDataCollator:
    def __init__(self, pad_id: int):
        self.pad_id = pad_id

    def __call__(self, features):
        input_ids_list = [f["input_ids"].flatten() for f in features]
        labels_list    = [f["labels"].flatten()    for f in features]

        input_ids = pad_sequence(input_ids_list, batch_first=True, padding_value=self.pad_id)
        labels    = pad_sequence(labels_list,    batch_first=True, padding_value=-100)
        attn      = (input_ids != self.pad_id).long()

        batch = {"input_ids": input_ids, "labels": labels, "attention_mask": attn}

        if "pixel_values" in features[0]:
            pvs = [f["pixel_values"].to(torch.bfloat16) for f in features]
            batch["pixel_values"] = torch.cat(pvs, dim=0)

        if "image_grid_thw" in features[0]:
            grids = [f["image_grid_thw"] for f in features]
            batch["image_grid_thw"] = torch.cat(grids, dim=0)

        return batch


collator = CADDataCollator(pad_id=processor.tokenizer.pad_token_id or 0)

# ============================================================
# 5. Callback
# ============================================================
class PrintCallback(TrainerCallback):
    def on_log(self, args, state, control, logs=None, **kwargs):
        if not logs: return
        step, total = state.global_step, state.max_steps
        epoch = logs.get("epoch", "?")
        # 日志中的 loss 是 gradient_accumulation_steps 步的累加
        # 真实 per-sample loss = loss / gradient_accumulation_steps
        parts = [f"step {step}/{total}  epoch {epoch:.4f}"]
        for k, fmt in [("loss","loss={:.4f}"), ("grad_norm","grad={:.4f}"),
                        ("learning_rate","lr={:.2e}"), ("eval_loss","eval_loss={:.4f}")]:
            if k in logs: parts.append(fmt.format(logs[k]))
        if "loss" in logs:
            real_loss = logs["loss"] / training_args.gradient_accumulation_steps
            parts.append(f"real_loss={real_loss:.4f}")
        print("  ".join(parts), flush=True)

# ============================================================
# 6. 训练参数
# ============================================================
training_args = TrainingArguments(
    output_dir     = OUTPUT_DIR,

    per_device_train_batch_size = 1,
    per_device_eval_batch_size  = 1,
    gradient_accumulation_steps = 16,

    learning_rate     = 1e-4,
    lr_scheduler_type = "cosine",
    warmup_ratio      = 0.05,
    weight_decay      = 0.01,

    num_train_epochs  = 6,

    bf16                          = True,
    gradient_checkpointing        = True,
    gradient_checkpointing_kwargs = {"use_reentrant": False},
    optim                         = "adamw_8bit",

    logging_steps    = 5,
    save_steps       = 100,
    save_total_limit = None,
    report_to        = "none",

    eval_strategy = "epoch",
    remove_unused_columns = False,
    dataloader_num_workers = 0,
)

# ============================================================
# 7. 启动训练
# ============================================================
print("🚀 开始训练...")
trainer = Trainer(
    model         = model,
    args          = training_args,
    train_dataset = train_dataset,
    eval_dataset  = eval_dataset,
    data_collator = collator,
    callbacks     = [PrintCallback()],
)

trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
total     = sum(p.numel() for p in model.parameters())
print(f"📈 可训练参数: {trainable/1e6:.1f}M / {total/1e6:.0f}M ({100*trainable/total:.2f}%)")

last_ckpt = get_last_checkpoint(OUTPUT_DIR) if os.path.isdir(OUTPUT_DIR) else None
if last_ckpt:
    print(f"🔄 发现存档 {last_ckpt}，断点续训...")
    stats = trainer.train(resume_from_checkpoint=last_ckpt)
else:
    print("🆕 全新训练...")
    stats = trainer.train()

save_path = os.path.join(OUTPUT_DIR, "final_adapter")
model.save_pretrained(save_path)
processor.save_pretrained(save_path)
processor.tokenizer.save_pretrained(save_path)
print(f"✅ 训练完成！Loss={stats.metrics['train_loss']:.4f}  路径={save_path}")

# ============================================================
# 8. Loss 曲线
# ============================================================
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

log_history = trainer.state.log_history
train_steps, train_losses, eval_steps, eval_losses = [], [], [], []
ga = training_args.gradient_accumulation_steps
for log in log_history:
    if "loss"      in log: train_steps.append(log["step"]); train_losses.append(log["loss"] / ga)
    if "eval_loss" in log: eval_steps.append(log["step"]);  eval_losses.append(log["eval_loss"])

if train_steps:
    fig, ax = plt.subplots(figsize=(12, 5))
    ax.plot(train_steps, train_losses, color="#4C72B0", linewidth=0.8, alpha=0.5, label="Train loss")
    w = min(20, len(train_losses)//4 or 1)
    sm = [sum(train_losses[max(0,i-w):i+1])/(min(i+1,w+1)) for i in range(len(train_losses))]
    ax.plot(train_steps, sm, color="#1A4A8A", linewidth=2, label=f"Train loss (smooth w={w})")
    if eval_losses:
        ax2 = ax.twinx()
        ax2.plot(eval_steps, eval_losses, color="#DD4444", linewidth=2,
                 marker="o", markersize=5, label="Eval loss")
        ax2.set_ylabel("Eval Loss", color="#DD4444"); ax2.tick_params(axis="y", colors="#DD4444")
        ax2.legend(loc="upper center")
    ax.set_xlabel("Step"); ax.set_ylabel("Train Loss"); ax.legend(loc="upper right")
    ax.set_title(f"Loss Curve | final train={sm[-1]:.4f}")
    ax.grid(axis="y", linestyle="--", alpha=0.4)
    fig.tight_layout()
    p = os.path.join(OUTPUT_DIR, "loss_curve.png")
    fig.savefig(p, dpi=150); plt.close()
    print(f"📊 Loss 曲线 → {p}")
