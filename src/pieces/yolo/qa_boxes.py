"""QA contact sheets of the piece-box rule: GT boxes (cylinder rule) drawn on stratified samples (source x elevation bin), >= 48 images, 6 tiles per sheet.
  python qa_boxes.py <outdir> [--seed 0]   (cwd = data checkout). Heights come from ycommon.HEIGHT (override with --heights P,N,B,R,Q,K)."""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y
from pose import focal_elev

COL = {1: (255, 200, 0), 2: (0, 200, 255), 3: (0, 255, 0), 4: (255, 0, 255), 5: (0, 0, 255), 6: (0, 255, 255)}  # BGR by type; white pieces solid, black dashed look via thinner


def draw(it, heights=None, tile=640):
    im = cv2.imread(it["path"])
    H, W = im.shape[:2]
    cam = Y.camera(it["corners"], W, H, it.get("f"))
    s = tile / max(W, H)
    im = cv2.resize(im, (int(W * s), int(H * s)), interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_CUBIC)
    c = it["corners"] * s
    cv2.polylines(im, [c.astype(np.int32).reshape(-1, 1, 2)], True, (255, 255, 255), 1)
    for k, (p, n) in enumerate(zip(c, ["a1", "h1", "h8", "a8"])):
        cv2.circle(im, tuple(int(v) for v in p), 4, (0, 0, 255) if k == 0 else (255, 0, 0), -1)
    for sq, cl, b in sorted(Y.board_boxes(cam, it["y"], heights), key=lambda t: t[2][3]):
        bb, lost = Y.clip_box(b, W, H)
        bb = (bb * s).astype(int)
        t = (cl - 1) % 6 + 1
        white = cl <= 6
        cv2.rectangle(im, (bb[0], bb[1]), (bb[2], bb[3]), COL[t], 2 if white else 1)
        cv2.putText(im, "PNBRQK"[t - 1] if white else "pnbrqk"[t - 1], (bb[0] + 1, bb[1] + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.38, COL[t], 1, cv2.LINE_AA)
    el = focal_elev(it["corners"], W, H, it.get("f"))[1]
    cv2.putText(im, f"{it['id'][:34]} elev {el:.0f}", (3, im.shape[0] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(im, f"{it['id'][:34]} elev {el:.0f}", (3, im.shape[0] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return im, el


def pick(items, n, rng, bins=None):
    """n items, spread over elevation bins when bins given"""
    for it in items:
        if "elev" not in it:
            im = cv2.imread(it["path"])
            h, w = im.shape[:2]
            it["elev"] = focal_elev(it["corners"], w, h, it.get("f"))[1]
    if not bins:
        return [items[i] for i in rng.choice(len(items), min(n, len(items)), replace=False)]
    out = []
    per = max(n // (len(bins) - 1), 1)
    for lo, hi in zip(bins[:-1], bins[1:]):
        c = [it for it in items if lo <= it["elev"] < hi]
        out += [c[i] for i in rng.choice(len(c), min(per, len(c)), replace=False)] if c else []
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--heights", default=None)
    a = ap.parse_args()
    hs = dict(zip(range(1, 7), map(float, a.heights.split(",")))) if a.heights else None
    rng = np.random.default_rng(a.seed)
    tr = Y.load_video_items("items_cls_train_sam") + Y.load_video_items("items_cls_val")
    sel = []
    for src, n, bins in (("yunker", 8, (0, 30, 45, 65, 91)), ("chessflow", 8, (0, 30, 45, 65, 91)), ("samryan", 8, (0, 91))):
        sel += pick([t for t in tr if t["src"] == src], n, rng, bins)
    sel += pick(Y.load_chessred("train"), 16, rng, (0, 30, 45, 60, 91))
    sel += pick(Y.load_fenit(), 12, rng, (0, 45, 65, 91))
    os.makedirs(a.out, exist_ok=True)
    tiles = [draw(it, hs)[0] for it in sel]
    for k in range(0, len(tiles), 6):
        row = []
        for r in range(2):
            ts = tiles[k + 3 * r : k + 3 * r + 3]
            if not ts:
                continue
            h = max(t.shape[0] for t in ts)
            ts = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 640 - t.shape[1], cv2.BORDER_CONSTANT) for t in ts]
            ts += [np.zeros((h, 640, 3), np.uint8)] * (3 - len(ts))
            row.append(np.hstack(ts))
        w = max(r.shape[1] for r in row)
        cv2.imwrite(f"{a.out}/sheet_{k // 6:02d}.jpg", np.vstack(row), [cv2.IMWRITE_JPEG_QUALITY, 85])
    print(len(sel), "images", len(tiles) // 6 + 1, "sheets")
