# ruff: noqa: SIM115
"""T1 step 1: automatic board detection (BASE BoardNet, real-trained) on the 50 ChessQ photos + overlay sheets for eyeballing.
  dibs submit ... -- python src/pieces/real/stress/chessq_detect.py
Writes results/pieces/real/stress/chessq_det.json {id: {"ok", "corners": 4x2 (cyclic CCW-visual, start arbitrary, px of the 2048-px copy), "n_matched"}}
and data/pieces/stress/chessq/det_sheet_<n>.jpg (10 photos per sheet, detected quad red, corner 0 green)."""

import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet

net = BoardNet().cuda().eval()
net.load_state_dict(torch.load("results/pieces/real/base/board/board.pt"))
M = [json.loads(line) for line in open("data/pieces/stress/chessq/metadata.jsonl")]
det, tiles = {}, []
for m in M:
    im = cv2.imread(f"data/pieces/stress/chessq/img/{m['id']}.jpg")
    lb, A = letterbox(im)
    d = fit_board(board_probs(net, to_input(lb)[None])[0], A)
    det[m["id"]] = {"ok": bool(d["ok"]), "corners": None if d["corners"] is None else np.asarray(d["corners"]).tolist(), "n_matched": d["n_matched"]}
    v = im.copy()
    if d["ok"]:
        c = np.asarray(d["corners"])
        cv2.polylines(v, [np.round(c).astype(np.int32)], True, (0, 0, 255), 4, cv2.LINE_AA)
        cv2.circle(v, tuple(np.round(c[0]).astype(int)), 14, (0, 255, 0), -1)
    cv2.putText(v, m["id"], (20, 70), 0, 2.2, (255, 255, 255), 8)
    cv2.putText(v, m["id"], (20, 70), 0, 2.2, (0, 0, 0), 3)
    tiles.append(cv2.resize(v, (360, 480)))
os.makedirs("results/pieces/real/stress", exist_ok=True)
json.dump(det, open("results/pieces/real/stress/chessq_det.json", "w"))
for s in range(0, 50, 10):
    cv2.imwrite(f"data/pieces/stress/chessq/det_sheet_{s // 10}.jpg", np.hstack(tiles[s : s + 10])[:, :], [cv2.IMWRITE_JPEG_QUALITY, 85])
print("detected ok:", sum(d["ok"] for d in det.values()), "/ 50")
