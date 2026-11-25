"""QA sheets for a build_combined.py dataset: draws the WRITTEN label files (not the rule) over images, stratified by source x elevation, 6 tiles per sheet.
  python qa_combined.py <dataset dir> <split> <outdir> [--per-source 6] [--seed 0]"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y

COL = {1: (255, 200, 0), 2: (0, 200, 255), 3: (0, 255, 0), 4: (255, 0, 255), 5: (0, 0, 255), 6: (0, 255, 255)}


def tile(ds, split, it, size=640):
    im = cv2.imread(it["path"])
    H, W = im.shape[:2]
    s = size / max(W, H)
    im = cv2.resize(im, (int(W * s), int(H * s)), interpolation=cv2.INTER_AREA)
    h, w = im.shape[:2]
    c = np.asarray(it["corners"]) * s
    cv2.polylines(im, [c.astype(np.int32).reshape(-1, 1, 2)], True, (255, 255, 255), 1)
    cv2.circle(im, tuple(int(v) for v in c[0]), 5, (0, 0, 255), -1)
    for ln in open(f"{ds}/labels/{split}/{it['id']}.txt"):
        k, cx, cy, bw, bh = ln.split()
        k = int(k)
        t = k % 6 + 1
        x0, y0, x1, y1 = int((float(cx) - float(bw) / 2) * w), int((float(cy) - float(bh) / 2) * h), int((float(cx) + float(bw) / 2) * w), int((float(cy) + float(bh) / 2) * h)
        cv2.rectangle(im, (x0, y0), (x1, y1), COL[t], 2 if k < 6 else 1)
        cv2.putText(im, ("PNBRQK" if k < 6 else "pnbrqk")[t - 1], (x0 + 1, y0 + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.38, COL[t], 1, cv2.LINE_AA)
    el = Y.view_angles(it["corners"], W, H, it.get("f"))[0]
    txt = f"{it['src']} {it['id']} elev {el:.0f}"
    cv2.putText(im, txt, (3, h - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(im, txt, (3, h - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return im, el


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("ds")
    ap.add_argument("split")
    ap.add_argument("out")
    ap.add_argument("--per-source", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    items = json.load(open(f"{a.ds}/index.json"))[a.split]
    rng = np.random.default_rng(a.seed)
    sel = []
    for src in sorted({i["src"] for i in items}):
        c = [i for i in items if i["src"] == src]
        for i in c:
            im = cv2.imread(i["path"])
            i["el"] = Y.view_angles(i["corners"], im.shape[1], im.shape[0], i.get("f"))[0] if len(c) <= 400 or True else 0
        c.sort(key=lambda i: i["el"])  # spread over elevation: take quantiles
        idx = np.unique(np.linspace(0, len(c) - 1, a.per_source).round().astype(int))
        sel += [c[j] for j in idx]
    os.makedirs(a.out, exist_ok=True)
    tl = [tile(a.ds, a.split, it)[0] for it in sel]
    for k in range(0, len(tl), 6):
        rows = []
        for r in range(2):
            ts = tl[k + 3 * r : k + 3 * r + 3]
            if not ts:
                continue
            hh = max(t.shape[0] for t in ts)
            ts = [cv2.copyMakeBorder(t, 0, hh - t.shape[0], 0, 640 - t.shape[1], cv2.BORDER_CONSTANT) for t in ts]
            ts += [np.zeros((hh, 640, 3), np.uint8)] * (3 - len(ts))
            rows.append(np.hstack(ts))
        cv2.imwrite(f"{a.out}/sheet_{k // 6:02d}.jpg", np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
    print(len(sel), "tiles", (len(tl) + 5) // 6, "sheets")
