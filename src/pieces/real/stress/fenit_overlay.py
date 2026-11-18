"""Overlay sheets for Fenit labels: image with board keypoints (numbered), 8x8 grid from the oriented corners (a1 red dot), piece base points labelled with the FEN class
at that square (green = agrees with the FEN, red = disagrees). usage: fenit_overlay.py out.jpg stem1 stem2 ... (up to 6 per sheet, 3 columns)"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fenit_labels import CHESS13, D, OUTER, assign, base_point, orient, parse_fen, parse_txt

out, stems = sys.argv[1], sys.argv[2:]
tiles = []
for st in stems:
    im = cv2.imread(f"{D}/img/{st}.jpg")
    H, W = im.shape[:2]
    lab = [f for f in os.listdir(f"{D}/txt") if f.endswith(".txt") and f.replace("-", "_").rsplit(".", 1)[0].rsplit(" ", 1)[0] == st][0]
    board, pieces = parse_txt(f"{D}/txt/{lab}", W, H)
    y = parse_fen(st)
    n_ok, k, rot = orient(board, pieces, y)
    for i, b in enumerate(board):
        cv2.circle(im, tuple(int(v) for v in b), 10, (0, 255, 255), -1)
        cv2.putText(im, str(i), tuple(int(v) + 12 for v in b), 0, 1.2, (0, 255, 255), 3)
    Hb = cv2.getPerspectiveTransform(OUTER, rot.astype(np.float32))
    for t in range(9):
        for a, b in (((t, 0), (t, 8)), ((0, t), (8, t))):
            p = cv2.perspectiveTransform(np.array([[a, b]], np.float32), Hb)[0]
            cv2.line(im, tuple(int(v) for v in p[0]), tuple(int(v) for v in p[1]), (0, 255, 0), 2)
    cv2.circle(im, tuple(int(v) for v in rot[0]), 14, (0, 0, 255), -1)
    a = assign(rot, pieces)
    for p in pieces:
        bp = base_point(p)
        cv2.circle(im, tuple(int(v) for v in bp), 5, (255, 0, 0), -1)
    for s_, c in a.items():
        ok = CHESS13[c] == y[s_]
        cx = Hb @ np.array([s_ % 8 + 0.5, s_ // 8 + 0.5, 1.0])
        cx = cx[:2] / cx[2]
        cv2.putText(im, c, (int(cx[0]) - 8, int(cx[1]) + 8), 0, 1.1, (0, 200, 0) if ok else (0, 0, 255), 3)
    n_p = int((y > 0).sum())
    cv2.putText(im, f"{st[:30]} agree {n_ok}/{n_p} boxes {len(pieces)}", (10, 40), 0, 1.2, (255, 255, 255), 4)
    cv2.putText(im, f"{st[:30]} agree {n_ok}/{n_p} boxes {len(pieces)}", (10, 40), 0, 1.2, (0, 0, 0), 2)
    tiles.append(cv2.resize(im, (640, int(640 * H / W))))
h = max(t.shape[0] for t in tiles)
tiles = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 0, cv2.BORDER_CONSTANT) for t in tiles]
rows = [np.hstack(tiles[i : i + 3] + [np.zeros_like(tiles[0])] * (3 - len(tiles[i : i + 3]))) for i in range(0, len(tiles), 3)]
cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
