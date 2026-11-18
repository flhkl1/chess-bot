# ruff: noqa: E741, SIM115, B007, B905, F841
"""Debug: draw projected grid, piece bboxes and occluder mask on rendered images (catches label-convention bugs).

python src/pieces/overlay.py data/pieces/smoke --n 12 --out results/pieces/overlay.jpg
"""

import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from common import grid_points_img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("--n", type=int, default=12)
    ap.add_argument("--out", default="results/pieces/overlay.jpg")
    a = ap.parse_args()
    recs = [json.loads(l) for l in open(os.path.join(a.root, "labels.jsonl"))][: a.n]
    tiles = []
    for r in recs:
        img = cv2.imread(os.path.join(a.root, "img", f"{r['id']:06d}.jpg"))
        g = grid_points_img(r)  # (9,9,2) indexed [rank_line, file_line]
        for i in range(9):
            cv2.polylines(img, [np.round(g[i]).astype(np.int32)], False, (0, 0, 255), 1, cv2.LINE_AA)
            cv2.polylines(img, [np.round(g[:, i]).astype(np.int32)], False, (0, 0, 255), 1, cv2.LINE_AA)
        cv2.circle(img, tuple(np.round(g[0, 0]).astype(int)), 6, (0, 255, 0), -1)  # a1 corner
        for p in r["pieces"]:
            x0, y0, x1, y1 = map(int, p["bbox"])
            cv2.rectangle(img, (x0, y0), (x1, y1), (255, 128, 0) if p["side"] == 0 else (0, 200, 255), 1)
            cv2.putText(img, p["t"], (x0, y0 - 2), 0, 0.4, (255, 255, 255), 1)
        if r["mask"]:
            m = (
                cv2.imread(os.path.join(a.root, "mask", f"{r['id']:06d}.png"), cv2.IMREAD_UNCHANGED)[..., 3]
                > 0
            )
            img[m] = (0.5 * img[m] + 0.5 * np.array([0, 255, 0])).astype(np.uint8)
        tiles.append(cv2.resize(img, (480, 360)))
    while len(tiles) % 4:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[i : i + 4]) for i in range(0, len(tiles), 4)]
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    cv2.imwrite(a.out, np.vstack(rows))


if __name__ == "__main__":
    main()
