# ruff: noqa: SIM115
"""T1 corners: refine the detector proposals (and hand-fixed rough quads) of ChessQ; write chessq_corners.json + overlay sheets with the 7x7 inner grid."""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]
from refine import h_from

det = json.load(open("results/pieces/real/stress/chessq_det.json"))
rough_path = "results/pieces/real/stress/chessq_corners_hand.json"  # hand-written rough quads {id: 4x2}, may be absent
hand = json.load(open(rough_path)) if os.path.exists(rough_path) else {}
from refine import refine

out, tiles = {}, []
for i in sorted(det):
    im = cv2.imread(f"data/pieces/stress/chessq/img/{i}.jpg")
    src = "hand" if i in hand else ("detector" if det[i]["ok"] else None)
    if src is None:
        out[i] = {"source": None}
        continue
    rough = np.array(hand[i] if i in hand else det[i]["corners"], float)
    q, info = refine(im, rough)
    out[i] = {"source": src, "rough": rough.tolist(), "refined": q.tolist(), **info}
    v = im.copy()
    H = h_from(q)
    for k in range(9):
        a = cv2.perspectiveTransform(np.array([[[k, 0.0]], [[k, 8.0]]]), H).reshape(2, 2)
        b = cv2.perspectiveTransform(np.array([[[0.0, k]], [[8.0, k]]]), H).reshape(2, 2)
        cv2.line(v, tuple(np.round(a[0]).astype(int)), tuple(np.round(a[1]).astype(int)), (0, 255, 0) if info["accepted"] else (0, 0, 255), 2, cv2.LINE_AA)
        cv2.line(v, tuple(np.round(b[0]).astype(int)), tuple(np.round(b[1]).astype(int)), (0, 255, 0) if info["accepted"] else (0, 0, 255), 2, cv2.LINE_AA)
    cv2.putText(v, f"{i} {src} inl {info['inliers']} rms {info['rms_sq'] if info['rms_sq'] is None else round(info['rms_sq'], 3)} {'OK' if info['accepted'] else 'REJ'}", (10, 60), 0, 1.6, (255, 255, 255), 6)
    cv2.putText(v, f"{i} {src} inl {info['inliers']} rms {info['rms_sq'] if info['rms_sq'] is None else round(info['rms_sq'], 3)} {'OK' if info['accepted'] else 'REJ'}", (10, 60), 0, 1.6, (0, 0, 0), 2)
    tiles.append((i, cv2.resize(v, (640, 853))))
json.dump(out, open("results/pieces/real/stress/chessq_corners.json", "w"))
for s in range(0, len(tiles), 6):
    row = [t for _, t in tiles[s : s + 6]]
    while len(row) % 3:
        row.append(np.zeros_like(row[0]))
    cv2.imwrite(f"data/pieces/stress/chessq/ref_sheet_{s // 6}.jpg", np.vstack([np.hstack(row[r : r + 3]) for r in range(0, len(row), 3)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
print("accepted", sum(1 for v in out.values() if v.get("accepted")), "of", len(out), "no-source", sum(1 for v in out.values() if v["source"] is None))
