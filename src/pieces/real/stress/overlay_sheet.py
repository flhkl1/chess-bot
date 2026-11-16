# ruff: noqa: SIM115
"""Overlay sheets of board corners: 8x8 grid (+ square-name letters a1/h1 corners) on each photo, 8 per sheet (4x2).
  python overlay_sheet.py <image_dir> <corners.json {id: 4x2 or {"corners": 4x2}}> <out_prefix> [id ...]"""
import json
import sys

import cv2
import numpy as np

d, cj, pref = sys.argv[1:4]
C = json.load(open(cj))
ids = sys.argv[4:] or sorted(k for k, v in C.items() if (v if isinstance(v, list) else v.get("corners")) is not None)
tiles = []
for i in ids:
    v = C[i]
    q = v if isinstance(v, list) else v["corners"]
    im = cv2.imread(f"{d}/{i}.jpg")
    q = np.asarray(q, np.float32)
    H = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), q)
    for k in range(9):
        for a, b in (([k, 0], [k, 8]), ([0, k], [8, k])):
            p = cv2.perspectiveTransform(np.array([[a], [b]], np.float32), H).reshape(2, 2)
            cv2.line(im, tuple(np.round(p[0]).astype(int)), tuple(np.round(p[1]).astype(int)), (0, 255, 0), max(1, im.shape[1] // 400), cv2.LINE_AA)
    cv2.circle(im, tuple(np.round(q[0]).astype(int)), max(6, im.shape[1] // 80), (0, 0, 255), -1)
    cv2.putText(im, i, (10, int(im.shape[0] * 0.05)), 0, im.shape[1] / 500, (255, 255, 255), 6)
    cv2.putText(im, i, (10, int(im.shape[0] * 0.05)), 0, im.shape[1] / 500, (0, 0, 0), 2)
    tiles.append(cv2.resize(im, (480, 640)))
for s in range(0, len(tiles), 8):
    row = tiles[s : s + 8]
    while len(row) < 8:
        row.append(np.zeros_like(tiles[0]))
    cv2.imwrite(f"{pref}_{s // 8}.jpg", np.vstack([np.hstack(row[:4]), np.hstack(row[4:])]), [cv2.IMWRITE_JPEG_QUALITY, 85])
print(len(tiles), "tiles,", (len(tiles) + 7) // 8, "sheets")
