"""Pick frames from a run's wrist video before shipping them (the video stays where it was downloaded).

  python select_frames.py RUN_DIR OUT_DIR [--step 3] [--still_every 1.0] [--diff 2.0]

Kept: every --step-th frame while the picture changes (mean absolute difference of a 160 x 90 grey thumbnail to the last kept frame
above --diff grey levels), and one frame per --still_every seconds while it does not (the arm holding a hover). Raw frames (not
undistorted), full size, JPEG quality 92, named by frame number; frames.csv gives frame number and time.
"""
import argparse
import os
import shutil

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("run")
ap.add_argument("out")
ap.add_argument("--step", type=int, default=3)
ap.add_argument("--still_every", type=float, default=1.0)
ap.add_argument("--diff", type=float, default=2.0)
a = ap.parse_args()
os.makedirs(f"{a.out}/wrist", exist_ok=True)
cap = cv2.VideoCapture(f"{a.run}/wrist.mp4")
fps = cap.get(cv2.CAP_PROP_FPS)
last, last_t, k, rows = None, -1e9, -1, []
while True:
    ok, fr = cap.read()
    if not ok:
        break
    k += 1
    if k % a.step:
        continue
    t = k / fps
    th = cv2.resize(cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY), (160, 90), interpolation=cv2.INTER_AREA).astype(np.float32)
    moving = last is None or float(np.abs(th - last).mean()) > a.diff
    if moving or t - last_t >= a.still_every:
        cv2.imwrite(f"{a.out}/wrist/{k:06d}.jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        rows.append((k, round(t, 3), int(moving)))
        last, last_t = th, t
with open(f"{a.out}/frames.csv", "w") as f:
    f.write("frame,t,moving\n")
    for r in rows:
        f.write(",".join(map(str, r)) + "\n")
for name in ("events.jsonl", "joints.jsonl"):
    if os.path.exists(f"{a.run}/{name}"):
        shutil.copy(f"{a.run}/{name}", a.out)
print(os.path.basename(os.path.normpath(a.run)), "frames", k + 1, "kept", len(rows), "moving", sum(r[2] for r in rows))
