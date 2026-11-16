"""Accepted frames -> training items [{path, corners (a1,h1,h8,a8 px), y (64 labels), f, video, src, id}] for train_real.py (--extra / --extra_val).
Merges all label rounds (latest decision per id wins: an id accepted in any round is accepted with that round's corners). BoardNet self-training takes at most
--cap frames per video from the TRAIN split (video diversity over near-duplicates); the classifier takes all accepted train frames. Never reads the test split here.
  python build_items.py --rounds r0,r1 --split train --cap 25 --out items.json"""
import argparse
import glob
import json
import os
import random
import sys

sys.path[:0] = ["src/pieces/real/stress", "src/pieces/multiset"]
from label_frames import fen_labels
from pose import focal_elev

ap = argparse.ArgumentParser()
ap.add_argument("--rounds", required=True)
ap.add_argument("--split", required=True)
ap.add_argument("--cap", type=int, default=0)
ap.add_argument("--out", required=True)
ap.add_argument("--seed", type=int, default=0)
a = ap.parse_args()
M = "data/pieces/multiset"
acc = {}
for rnd in a.rounds.split(","):
    for fpath in sorted(glob.glob(f"{M}/labels/{rnd}/*_{a.split}_*.jsonl")):
        for line in open(fpath):
            r = json.loads(line)
            if r["accepted"]:
                acc[r["id"]] = r
paths = {}
for d in glob.glob(f"{M}/crops/*_{a.split}_s*"):
    if os.path.isdir(d):
        for f in os.listdir(f"{d}/{a.split}"):
            if f.endswith(".jpg"):
                paths[f[:-4]] = f"{d}/{a.split}/{f}"
by = {}
for i, r in acc.items():
    if i in paths:
        by.setdefault(r["video"], []).append(r)
rnd = random.Random(a.seed)
items = []
for v, rs in sorted(by.items()):
    rs.sort(key=lambda r: r["id"])
    if a.cap and len(rs) > a.cap:
        rs = rnd.sample(rs, a.cap)
    for r in rs:
        h, w = r["shape"]
        try:
            f = focal_elev(r["corners"], w, h)[0]
        except Exception:  # noqa: BLE001
            f = float(max(h, w))
        items.append({"id": r["id"], "path": paths[r["id"]], "corners": r["corners"], "y": fen_labels(r["fen"]).tolist(), "f": f, "video": v, "src": r["src"]})
json.dump(items, open(a.out, "w"))
print(len(items), "items from", len(by), "videos ->", a.out)
