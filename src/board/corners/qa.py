"""Contact sheet of wrist renders with their corner labels: green = the camera sees the corner (bright = clean), red = hidden.

  python qa.py RENDER_DIR [RENDER_DIR ...] --out sheet.jpg [--n 12]
"""
import argparse
import json
import random

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("dirs", nargs="+")
ap.add_argument("--out", required=True)
ap.add_argument("--n", type=int, default=12)
ap.add_argument("--seed", type=int, default=0)
a = ap.parse_args()
recs = [(d, json.loads(l)) for d in a.dirs for l in open(f"{d}/labels.jsonl")]
random.Random(a.seed).shuffle(recs)
tiles = []
for d, r in recs[: a.n]:
    im = cv2.imread(f"{d}/img/{r['id']:06d}.jpg")
    for i, j, x, y, vis, clean in r["corners"]:
        col = ((0, 255, 0) if clean == 4 else (0, 150, 0)) if vis else (0, 0, 255)
        cv2.circle(im, (int(round(x)), int(round(y))), 4 if vis else 3, col, -1 if vis else 1)
    txt = f"{r['id']} h={r['height']:.1f}sq el={r['el']:.0f} hinge={r['hinge']:.2f} glare={int(r['glare'])} vis={sum(c[4] for c in r['corners'])}/{len(r['corners'])}"
    cv2.putText(im, txt, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
    cv2.putText(im, txt, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    tiles.append(im)
while len(tiles) % 3:
    tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite(a.out, np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
