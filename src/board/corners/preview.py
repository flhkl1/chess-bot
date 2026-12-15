"""Look at the training data before training: the raw sources with their labels, then samples exactly as the model gets them.

  python preview.py --synth DIR [DIR ...] --real ITEMS.jsonl --out OUTDIR
Green dot = a visible corner (the model must fire there); yellow ring = ignored (no loss); darkened area = no loss;
anywhere else without a mark the model must stay silent.
"""
import argparse
import collections
import os
import random
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import data as D  # noqa: E402


def draw(im, P, I, txt=None, r=4):
    im = im.copy()
    for x, y in I:
        cv2.circle(im, (int(round(x)), int(round(y))), r + 2, (0, 230, 255), 2)
    for x, y in P:
        cv2.circle(im, (int(round(x)), int(round(y))), r, (0, 255, 0), -1)
        cv2.circle(im, (int(round(x)), int(round(y))), r, (0, 0, 0), 1)
    if txt:
        cv2.putText(im, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
        cv2.putText(im, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    return im


def fit(im, w, h):
    s = min(w / im.shape[1], h / im.shape[0])
    im = cv2.resize(im, (int(im.shape[1] * s), int(im.shape[0] * s)), interpolation=cv2.INTER_AREA)
    out = np.full((h, w, 3), 30, np.uint8)
    y0, x0 = (h - im.shape[0]) // 2, (w - im.shape[1]) // 2
    out[y0:y0 + im.shape[0], x0:x0 + im.shape[1]] = im
    return out, s, x0, y0


def grid(tiles, cols):
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    return np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])


ap = argparse.ArgumentParser()
ap.add_argument("--synth", nargs="+", required=True)
ap.add_argument("--real", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--seed", type=int, default=3)
ap.add_argument("--robot", default=None)
ap.add_argument("--jaws", default=None)
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
rnd = random.Random(a.seed)
S = D.synth_items(a.synth)
R = D.load_items(a.real) + (D.load_items(a.robot) if a.robot else [])
if a.jaws:
    D.load_jaws(a.jaws)
# 1. raw sources
tiles = []
for it in rnd.sample(S, 6):
    im = cv2.imread(it["img"])
    tiles.append(draw(im, it["pos"], it["ign"], "synthetic wrist render"))
by = collections.defaultdict(list)
for it in R:
    by[it["src"]].append(it)
picks = [it for src in sorted(by) for it in rnd.sample(by[src], min(2, len(by[src])))][:6]
for it in picks:
    im = cv2.imread(it["img"])
    t, s, x0, y0 = fit(im, 640, 360)
    f = lambda p: np.asarray(p, float).reshape(-1, 2) * s + [x0, y0]  # noqa: E731
    tiles.append(draw(t, f(it["pos"]), f(it["ign"]), f"real: {it['src']}", 3))
cv2.imwrite(f"{a.out}/1_sources.jpg", grid(tiles, 3), [cv2.IMWRITE_JPEG_QUALITY, 88])
# 2. what the model gets (synth 3 : real 1)
tiles = []
srcs = sorted(by)
for k in range(16):
    it = rnd.choice(by[srcs[(k // 4) % len(srcs)]]) if k % 4 == 3 else rnd.choice(S)
    r = random.Random(a.seed * 1000 + k)
    np.random.seed(k)
    im, P, I, region = D.augment(cv2.imread(it["img"]), it["pos"], it["ign"], it["all"], r, it["kind"], it.get("quad") if it.get("src") in D.OFFBOARD_IGNORE else None)
    if region is not None:  # no loss there: shown darker
        im = np.where(region[..., None] > 0, (im * 0.45).astype(np.uint8), im)
    tiles.append(draw(im, P, I, f"{it['kind']}{': ' + it['src'] if it['kind'] == 'real' else ''}  {len(P)} corners, {len(I)} ignored", 3))
cv2.imwrite(f"{a.out}/2_model_input.jpg", grid(tiles, 4), [cv2.IMWRITE_JPEG_QUALITY, 88])
print("synth", len(S), "real", len(R), dict(collections.Counter(it["src"] for it in R)))
