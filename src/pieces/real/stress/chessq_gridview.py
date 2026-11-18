# ruff: noqa: SIM115
"""Gridded views for hand-reading board corners. Each tile is resized to TILE px wide; grid lines every 100 ORIGINAL pixels are drawn after
resizing and labelled in original pixel coordinates of data/pieces/stress/<set>/img/<id>.jpg.
  [SET=chessq] [TILE=760] [COLS=2] [SHOW=json path of quads to draw in green] python chessq_gridview.py out.jpg id id ..."""
import json
import os
import sys

import cv2
import numpy as np

out, ids = sys.argv[1], sys.argv[2:]
SET = os.environ.get("SET", "chessq")
T = int(os.environ.get("TILE", 760))
C = int(os.environ.get("COLS", 2))
show = json.load(open(os.environ["SHOW"])) if os.environ.get("SHOW") else {}
tiles = []
for i in ids:
    im = cv2.imread(f"data/pieces/stress/{SET}/img/{i}.jpg")
    h, w = im.shape[:2]
    s = T / w
    v = cv2.resize(im, (T, int(h * s)))
    for x in range(0, w, 100):
        cv2.line(v, (int(x * s), 0), (int(x * s), v.shape[0]), (0, 255, 255) if x % 500 == 0 else (0, 190, 190), 1)
        cv2.putText(v, str(x), (int(x * s) + 2, 14), 0, 0.45, (0, 0, 255), 1)
    for y in range(0, h, 100):
        cv2.line(v, (0, int(y * s)), (T, int(y * s)), (0, 255, 255) if y % 500 == 0 else (0, 190, 190), 1)
        cv2.putText(v, str(y), (2, int(y * s) + 14), 0, 0.45, (0, 0, 255), 1)
    if i in show:
        q = show[i] if isinstance(show[i], list) else show[i]["corners"]
        cv2.polylines(v, [np.round(np.array(q) * s).astype(np.int32)], True, (0, 255, 0), 2, cv2.LINE_AA)
    cv2.putText(v, f"{i} ({w}x{h})", (T - 230, 40), 0, 0.9, (255, 255, 255), 4)
    cv2.putText(v, f"{i} ({w}x{h})", (T - 230, 40), 0, 0.9, (0, 0, 0), 1)
    tiles.append(v)
H = max(t.shape[0] for t in tiles)
tiles = [cv2.copyMakeBorder(t, 0, H - t.shape[0], 0, 0, cv2.BORDER_CONSTANT) for t in tiles]
while len(tiles) % C:
    tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite(out, np.vstack([np.hstack(tiles[r : r + C]) for r in range(0, len(tiles), C)]), [cv2.IMWRITE_JPEG_QUALITY, 88])
