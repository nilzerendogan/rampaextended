"""
RAMPA VLM servisi.
Quest/Unity bir JPEG gonderir, bu servis onu Ollama'daki VLM'e (qwen2.5vl) iletir,
cevaptaki kutulari ayiklayip JSON olarak geri dondurur.
"""
import base64
import io
import json
import os
import re
import time

import requests
from flask import Flask, jsonify, request
from PIL import Image, ImageDraw, ImageOps

OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434")
MODEL = os.environ.get("VLM_MODEL", "qwen2.5vl:7b")
MAX_SIDE = int(os.environ.get("MAX_SIDE", "4096"))
NUM_CTX = int(os.environ.get("NUM_CTX", "8192"))
PORT = int(os.environ.get("PORT", "8000"))
DEBUG_IMAGE = os.environ.get("DEBUG_IMAGE", "last_detection.jpg")

DEFAULT_QUERY = "Detect every object on the table, including large bowls."
FORMAT_HINT = (
    ' Answer only with JSON: [{"label": "...", "bbox_2d": [x1, y1, x2, y2]}]'
)

app = Flask(__name__)


def parse_detections(text):
    text = text.strip()
    fence = re.search(r"```(?:json)?\s*(.*?)```", text, re.DOTALL)
    if fence:
        text = fence.group(1).strip()
    start, end = text.find("["), text.rfind("]")
    if start == -1 or end == -1 or end < start:
        return []
    try:
        data = json.loads(text[start : end + 1])
    except json.JSONDecodeError:
        return []
    out = []
    for item in data if isinstance(data, list) else []:
        box = item.get("bbox_2d") or item.get("bbox")
        if not isinstance(box, (list, tuple)) or len(box) != 4:
            continue
        try:
            x1, y1, x2, y2 = [float(v) for v in box]
        except (TypeError, ValueError):
            continue
        out.append({"label": str(item.get("label", "")), "box": [x1, y1, x2, y2]})
    return out


def ask_vlm(jpeg_bytes, prompt):
    payload = {
        "model": MODEL,
        "stream": False,
        "options": {"num_ctx": NUM_CTX, "temperature": 0},
        "messages": [
            {
                "role": "user",
                "content": prompt,
                "images": [base64.b64encode(jpeg_bytes).decode("ascii")],
            }
        ],
    }
    r = requests.post(f"{OLLAMA_URL}/api/chat", json=payload, timeout=300)
    r.raise_for_status()
    return r.json()["message"]["content"]


@app.get("/health")
def health():
    return jsonify(ok=True, model=MODEL)


@app.post("/detect")
def detect():
    t0 = time.time()
    raw = request.get_data()
    if not raw:
        return jsonify(error="bos govde: JPEG bytes gonderin"), 400
    try:
        img = ImageOps.exif_transpose(Image.open(io.BytesIO(raw))).convert("RGB")
    except Exception as e:
        return jsonify(error=f"gorsel acilamadi: {e}"), 400

    orig_w, orig_h = img.size
    scale = min(1.0, MAX_SIDE / max(orig_w, orig_h))
    send_img = img.resize((round(orig_w * scale), round(orig_h * scale))) if scale < 1 else img
    sw, sh = send_img.size

    buf = io.BytesIO()
    send_img.save(buf, format="JPEG", quality=90)

    query = request.args.get("q", DEFAULT_QUERY)
    try:
        answer = ask_vlm(buf.getvalue(), query + FORMAT_HINT)
    except requests.RequestException as e:
        return jsonify(error=f"Ollama'ya ulasilamadi: {e}"), 502

    dets = []
    for d in parse_detections(answer):
        x1, y1, x2, y2 = d["box"]
        ox = [x1 / sw * orig_w, y1 / sh * orig_h, x2 / sw * orig_w, y2 / sh * orig_h]
        dets.append(
            {
                "label": d["label"],
                "bbox": [round(v, 1) for v in ox],
                "bbox_norm": [
                    round(ox[0] / orig_w, 4),
                    round(ox[1] / orig_h, 4),
                    round(ox[2] / orig_w, 4),
                    round(ox[3] / orig_h, 4),
                ],
            }
        )

    if DEBUG_IMAGE:
        dbg = img.copy()
        draw = ImageDraw.Draw(dbg)
        for d in dets:
            draw.rectangle(d["bbox"], outline="red", width=max(3, orig_w // 200))
            draw.text((d["bbox"][0] + 6, d["bbox"][1] + 6), d["label"], fill="red")
        dbg.save(DEBUG_IMAGE)

    return jsonify(
        width=orig_w,
        height=orig_h,
        detections=dets,
        seconds=round(time.time() - t0, 2),
        raw_answer=answer,
    )


if __name__ == "__main__":
    print(f"VLM servisi: http://0.0.0.0:{PORT}  (model: {MODEL}, Ollama: {OLLAMA_URL})")
    app.run(host="0.0.0.0", port=PORT)
