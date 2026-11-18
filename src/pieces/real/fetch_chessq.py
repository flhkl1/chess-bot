# ruff: noqa: SIM115
"""Fetch the 50 ChessQ Test photos (HF joelseytre/chessq-test, CC BY-NC 4.0; TEST ONLY, never train on it, never commit) and store each
downscaled to <= 2048 px long side as JPEG q95 in data/pieces/stress/chessq/img/<id>.jpg (gitignored).  python src/pieces/real/fetch_chessq.py"""

import io
import json
import os
import urllib.request

import cv2
import numpy as np

UA = {"User-Agent": "chess-piece-research/0.1 (course project; benchmark evaluation)"}
os.makedirs("data/pieces/stress/chessq/img", exist_ok=True)
for line in open("data/pieces/stress/chessq/metadata.jsonl"):
    m = json.loads(line)
    out = f"data/pieces/stress/chessq/img/{m['id']}.jpg"
    if os.path.exists(out):
        continue
    url = f"https://huggingface.co/datasets/joelseytre/chessq-test/resolve/main/data/test/{m['file_name']}"
    b = urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=120).read()
    im = cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR)
    s = 2048 / max(im.shape[:2])
    if s < 1:
        im = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    cv2.imwrite(out, im, [cv2.IMWRITE_JPEG_QUALITY, 95])
    print(m["id"], im.shape, flush=True)
