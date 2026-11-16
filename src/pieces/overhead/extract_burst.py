# ruff: noqa: SIM115
"""E2: the first 5 and last 5 frames of each episode (arm still parked) as JPEG q95: data/kripner_real/frames/ep<N>_f<i>.jpg (first), ep<N>_l<i>.jpg (last, l4 = last frame)."""
import argparse
import json
import sys

import cv2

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
for ep in eps[a.shard :: a.nshard]:
    L = len(ds.episode_rows(ep))
    idx = list(range(5)) + [L - 5 + i for i in range(5)]
    fr = ds.frames("observation.images.overhead", ep, frame_indices=idx)
    for i, k in enumerate(idx):
        cv2.imwrite(f"{R}/frames/ep{ep:03d}_{'f' if i < 5 else 'l'}{i % 5}.jpg", fr[k][..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
print("done")
