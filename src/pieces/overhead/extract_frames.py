# ruff: noqa: SIM115
"""Extract raw (distorted) overhead frames of Kripner's real SO-101 king-move episodes (HF Kripi/so101-chess-king-moves-real, Apache-2.0; AV1 video, local under data/kripner_real).
Per episode: first frame, last frame, three mid frames (25/50/75%) as JPEG q95 in data/kripner_real/frames/, and the per-pixel median of 21 evenly spaced frames (arm removed) as
ep<N>_median.jpg. Resumable; episodes 20 (dropped) and 94 (no stage marks) are skipped.   python extract_frames.py [--shard k --nshard n]"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, "src/data")
from lerobot_ds import LeRobotDataset

ap = argparse.ArgumentParser()
ap.add_argument("--shard", type=int, default=0)
ap.add_argument("--nshard", type=int, default=1)
a = ap.parse_args()
R = "data/kripner_real"
ds = LeRobotDataset(R)
o = json.load(open(f"{R}/meta/outcomes.json"))["outcomes"]
eps = [e["episode_index"] for e in ds.episodes if o.get(str(e["episode_index"])) == "good" and e["episode_index"] != 94]
os.makedirs(f"{R}/frames", exist_ok=True)
t0 = time.time()
for ep in eps[a.shard :: a.nshard]:
    if os.path.exists(f"{R}/frames/ep{ep:03d}_median.jpg"):
        continue
    L = len(ds.episode_rows(ep))
    idx = sorted(set([0, L - 1, L // 4, L // 2, 3 * L // 4] + list(np.linspace(0, L - 1, 21).astype(int))))
    fr = ds.frames("observation.images.overhead", ep, frame_indices=idx)
    imgs = {i: fr[i][..., ::-1] for i in fr}
    for name, i in (("first", 0), ("last", L - 1), ("m25", L // 4), ("m50", L // 2), ("m75", 3 * L // 4)):
        cv2.imwrite(f"{R}/frames/ep{ep:03d}_{name}.jpg", imgs[i], [cv2.IMWRITE_JPEG_QUALITY, 95])
    med = np.median(np.stack([imgs[i] for i in sorted(imgs) if i in set(np.linspace(0, L - 1, 21).astype(int))]), axis=0).astype(np.uint8)
    cv2.imwrite(f"{R}/frames/ep{ep:03d}_median.jpg", med, [cv2.IMWRITE_JPEG_QUALITY, 95])
    print(ep, L, f"{time.time() - t0:.0f}s", flush=True)
print("done", len(eps))
