# server.py
import os, uuid, asyncio, shutil, tempfile
from pathlib import Path
from fastapi import FastAPI, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from concurrent.futures import ThreadPoolExecutor

app = FastAPI()
executor = ThreadPoolExecutor(max_workers=1)  # 推理串行，防止显存冲突

# 任务状态表
tasks: dict[str, dict] = {}
# WebSocket 连接表
ws_clients: dict[str, WebSocket] = {}

RESULT_DIR = Path("./results")
RESULT_DIR.mkdir(exist_ok=True)

# ---- 启动时加载模型 ----
from inference import load_model, infer_one, seq_to_step
print("加载模型...")
model, processor = load_model()
print("模型就绪")


# ---- 推理函数（在线程池中运行）----
def run_inference(task_id: str, img_path: str):
    try:
        tasks[task_id]["status"] = "running"
        seq = infer_one(img_path, model, processor)

        step_path = str(RESULT_DIR / f"{task_id}.step")
        ok = seq_to_step(seq, step_path, q=14)

        if ok:
            tasks[task_id]["status"]    = "done"
            tasks[task_id]["step_path"] = step_path
        else:
            tasks[task_id]["status"] = "failed"
            tasks[task_id]["error"]  = "STEP 生成失败"
    except Exception as e:
        tasks[task_id]["status"] = "failed"
        tasks[task_id]["error"]  = str(e)
    finally:
        # 清理临时图片
        if os.path.exists(img_path):
            os.remove(img_path)


# ---- 推理完成后通知 WebSocket 客户端 ----
async def notify_client(task_id: str):
    task = tasks[task_id]
    ws   = ws_clients.get(task_id)
    if ws is None:
        return
    try:
        if task["status"] == "done":
            await ws.send_json({
                "status":       "done",
                "download_url": f"/download/{task_id}",
            })
        else:
            await ws.send_json({
                "status": "failed",
                "error":  task.get("error", "未知错误"),
            })
    except Exception:
        pass


# ---- 接口 1：上传图片，提交推理任务 ----
@app.post("/predict")
async def predict(file: UploadFile):
    task_id = str(uuid.uuid4())

    # 保存图片到临时文件
    with tempfile.NamedTemporaryFile(suffix=".png", delete=False) as tmp:
        shutil.copyfileobj(file.file, tmp)
        img_path = tmp.name

    # 初始化任务状态
    tasks[task_id] = {"status": "queued", "step_path": None}

    # 提交到线程池异步推理
    loop = asyncio.get_event_loop()
    def _run_and_notify():
        run_inference(task_id, img_path)
        asyncio.run_coroutine_threadsafe(notify_client(task_id), loop)

    executor.submit(_run_and_notify)

    return {"task_id": task_id}


# ---- 接口 2：WebSocket 等待推理结果 ----
@app.websocket("/ws/{task_id}")
async def websocket_endpoint(websocket: WebSocket, task_id: str):
    await websocket.accept()
    ws_clients[task_id] = websocket

    try:
        # 如果提交时推理已经完成，立即通知
        if task_id in tasks and tasks[task_id]["status"] == "done":
            await notify_client(task_id)

        # 保持连接直到客户端断开
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        ws_clients.pop(task_id, None)


# ---- 接口 3：下载 STEP 文件 ----
@app.get("/download/{task_id}")
async def download(task_id: str):
    task = tasks.get(task_id)
    if task is None:
        return {"error": "任务不存在"}
    if task["status"] != "done":
        return {"error": f"任务状态: {task['status']}"}

    step_path = task["step_path"]
    return FileResponse(
        step_path,
        filename=f"{task_id}.step",
        media_type="application/octet-stream",
    )


# ---- 接口 4：查询状态（备用，WebSocket 断线时用）----
@app.get("/status/{task_id}")
async def status(task_id: str):
    task = tasks.get(task_id)
    if task is None:
        return {"status": "not_found"}
    return {"status": task["status"]}