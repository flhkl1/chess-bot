"""QA contact sheets: frames with the oriented grid (a1 = red dot) and FEN letters drawn on at the squares. Accepted frames (random, spread over videos) or rejected frames (best
candidate grid, 'agree/second' printed). usage: qa_sheet.py <labels.jsonl> <crop_dirs comma> <accepted|rejected> <n> <out_prefix> [--per-sheet 20] [--seed 0]"""
import json
import os
import random
import sys

import cv2
import numpy as np

sys.path.insert(0, "src/pieces/real/stress")
import deck_lib as L  # noqa: E402

CH = {i + 1: c for i, c in enumerate("PNBRQKpnbrqk")}
lab, dirs, mode, n, pre = sys.argv[1], sys.argv[2].split(","), sys.argv[3], int(sys.argv[4]), sys.argv[5]
per = 20
seed = 0
rows = [json.loads(line) for line in open(lab)]
rows = [r for r in rows if (r["accepted"] if mode == "accepted" else not r["accepted"] and r.get("corners"))]
rnd = random.Random(seed)
by = {}
for r in rows:
    by.setdefault(r["video"], []).append(r)
vids = sorted(by)
rnd.shuffle(vids)
pick = []
while len(pick) < min(n, len(rows)) and vids:
    for v in list(vids):
        if by[v] and len(pick) < n:
            pick.append(by[v].pop(rnd.randrange(len(by[v]))))
        if not by[v]:
            vids.remove(v)
files = {}
for d in dirs:
    for sp in ("", "train", "validation", "test"):
        p = f"{d}/{sp}" if sp else d
        if os.path.isdir(p):
            for f in os.listdir(p):
                if f.endswith(".jpg"):
                    files[f[:-4]] = f"{p}/{f}"
sys.path.insert(0, "src/pieces/multiset")
from label_frames import fen_labels  # noqa: E402

ims, labs = [], []
for r in pick:
    im = cv2.imread(files[r["id"]])
    y = fen_labels(r["fen"])
    ims.append(L.draw_preds(im, r["corners"], y, y, 520))
    labs.append(f"{r['id'][:11]} {r.get('agree')}/{r.get('second')}" + ("" if mode == "accepted" else f" st{r.get('stage')} nc{r.get('ncand')}"))
for s in range(0, len(ims), per):
    cv2.imwrite(f"{pre}_{s // per}.jpg", L.mosaic(ims[s : s + per], 5, 400, labs[s : s + per]), [cv2.IMWRITE_JPEG_QUALITY, 85])
print(len(pick), "frames,", len({r["video"] for r in pick}), "videos ->", (len(ims) + per - 1) // per, "sheets")
