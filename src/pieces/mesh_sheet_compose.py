# ruff: noqa: SIM115
"""Compose per-mesh turntable PNGs into labelled contact sheets (cv2)."""

import json
import os
import sys

import cv2
import numpy as np

lib, sheets, out = sys.argv[1:4]
per = int(sys.argv[4]) if len(sys.argv) > 4 else 10
idx = json.load(open(os.path.join(lib, "index.json")))
for s in range(0, len(idx), per):
    rows = []
    for m in idx[s : s + per]:
        ims = [cv2.imread(os.path.join(sheets, f"{m['id']}_{k}.png")) for k in range(3)]
        tile = np.hstack(ims)
        cv2.putText(tile, f"{m['id']}  [{m['type']}]", (4, 18), 0, 0.55, (0, 0, 255), 2)
        rows.append(tile)
    while len(rows) % 2:
        rows.append(np.full_like(rows[0], 255))
    grid = np.vstack([np.hstack(rows[i : i + 2]) for i in range(0, len(rows), 2)])
    cv2.imwrite(f"{out}_{s // per}.jpg", grid, [cv2.IMWRITE_JPEG_QUALITY, 90])
print("sheets:", (len(idx) + per - 1) // per)
