"""Cut the real gripper jaws out of the robot's wrist video, for pasting into training images (data.py).

  python jaws.py --run RUN_DIR --out OUT --calib calib [--swap_rb no]      (RUN_DIR: frames picked by select_frames.py)

The jaws are fixed to the camera while everything else moves, so over many frames of a run a jaw pixel barely changes: mask = pixels in
the lower part of the frame whose median absolute deviation over the run is small, cleaned (largest blobs touching the bottom edge).
Cutouts (RGBA, 640 x 360, undistorted like the model's input) are taken from frames spread over the run, so the light on them varies.
"""
import argparse
import json
import os

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--calib", default="calib")
    ap.add_argument("--swap_rb", default="no")
    ap.add_argument("--n", type=int, default=8)
    a = ap.parse_args()
    d = json.load(open(f"{a.calib}/camera_intrinsics_wrist.json"))
    K, dist = np.array(d["K"], float), np.array(d["dist"], float).ravel()
    import glob
    files = sorted(glob.glob(f"{a.run}/wrist/*.jpg"))
    files = [files[i] for i in np.linspace(0, len(files) - 1, min(240, len(files))).astype(int)]
    frames = []
    m1 = m2 = None
    for fn in files:
        fr = cv2.imread(fn)
        if fr is None:
            continue
        if a.swap_rb == "yes":
            fr = fr[:, :, ::-1].copy()
        if m1 is None:
            m1, m2 = cv2.initUndistortRectifyMap(K, dist, None, K, fr.shape[1::-1], cv2.CV_32FC1)
        und = cv2.remap(fr, m1, m2, cv2.INTER_LINEAR)
        frames.append(cv2.resize(und, (und.shape[1] // 2, und.shape[0] // 2), interpolation=cv2.INTER_AREA))
    F = np.stack(frames).astype(np.float32)
    med = np.median(F, 0)
    mad = np.median(np.abs(F - med[None]), 0).max(2)
    h, w = mad.shape
    still = (mad < 22).astype(np.uint8)  # jaw pixels still change 12-20 grey levels (exposure); the moving scene changes far more
    still[: int(0.35 * h)] = 0
    still = cv2.morphologyEx(still, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    still = cv2.morphologyEx(still, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(still)
    keep = np.zeros_like(still)
    for c in range(1, n):
        x, y, bw, bh, area = st[c]
        if y + bh >= h - 2 and area > 0.004 * h * w:
            keep[lab == c] = 1
    os.makedirs(a.out, exist_ok=True)
    alpha = cv2.GaussianBlur(keep.astype(np.float32), (0, 0), 1.2)
    cv2.imwrite(f"{a.out}/mask.png", (keep * 255).astype(np.uint8))
    cv2.imwrite(f"{a.out}/mad.png", np.clip(mad * 8, 0, 255).astype(np.uint8))
    run = os.path.basename(os.path.normpath(a.run))
    for k, i in enumerate(np.linspace(0, len(frames) - 1, a.n).astype(int)):
        rgba = np.dstack([frames[i], (alpha * 255).astype(np.uint8)])
        cv2.imwrite(f"{a.out}/jaw_{run}_{k:02d}.png", rgba)
    print(json.dumps({"frames": len(frames), "jaw_fraction": round(float(keep.mean()), 4), "blobs": int(n - 1)}))


if __name__ == "__main__":
    main()
