"""Synthetic crop set through the real pipeline (render -> detect -> crop), same format as chessred.py export.
Sanity check for train.py; not a substitute for real data.
  python make_synth_crops.py --n 300 --out data/crops_synth
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "board"))
import crops
import synth

CLASSES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--px", type=int, default=32)
    ap.add_argument("--up", type=float, default=0.5)
    ap.add_argument("--out", default="data/crops_synth")
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    cam = synth.Camera()
    pad = 0.1
    hh = int(round((1 + 2 * pad + a.up) * a.px))
    ww = int(round((1 + 2 * pad) * a.px))
    os.makedirs(a.out, exist_ok=True)
    X = np.lib.format.open_memmap(os.path.join(a.out, "X.npy"), "w+", np.uint8, (a.n * 64, hh, ww, 3))
    y = np.zeros(a.n * 64, np.int64)
    grp = np.zeros_like(y)
    iid = np.zeros_like(y)
    kept = 0
    for i in range(a.n):
        occ = synth.start_occupancy() if i % 4 == 0 else synth.random_occupancy(rng, int(rng.integers(4, 30)))
        img, g = synth.render(
            rng,
            cam=cam,
            tx=rng.uniform(-60, 60),
            ty=rng.uniform(-60, 60),
            yaw=rng.uniform(-30, 30),
            occupancy=occ,
        )
        c, _ = crops.square_crops(
            img, g["H"], px_per_sq=a.px, pad=pad, up=a.up
        )  # GT pose: isolates the classifier
        X[kept * 64 : (kept + 1) * 64] = c[:, :hh, :ww]
        lab = np.zeros(64, np.int64)
        for (f, r), ch in occ.items():
            lab[r * 8 + f] = CLASSES.index(ch)
        y[kept * 64 : (kept + 1) * 64] = lab
        grp[kept * 64 : (kept + 1) * 64] = i // 10
        iid[kept * 64 : (kept + 1) * 64] = i
        kept += 1
    X.flush()
    np.savez(os.path.join(a.out, "meta.npz"), y=y, group=grp, image_id=iid, classes=np.array(CLASSES))
    print(f"wrote {kept * 64} crops {hh}x{ww} -> {a.out}; counts {np.bincount(y, minlength=13).tolist()}")
