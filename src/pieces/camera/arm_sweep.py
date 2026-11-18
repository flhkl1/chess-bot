"""Arm metrics per sweep placement: share of squares / of sampled pieces hidden by the arm (READY, AWAY, HOME) and lens clearance.
python arm_sweep.py SWEEP_DIR OUT.json"""
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).parent))
import armgeom
from fit import place
from geom import Cam, KRIPNER

SWEPT = None
MESH = {}


def min_dist(Q, chunk=1_000_000):
    """Smallest distance (mm) from the query points to the sampled arm working volume (brute force, chunked)."""
    Q = np.asarray(Q, np.float32)
    best = np.inf
    for i in range(0, len(SWEPT), chunk):
        P = SWEPT[i:i + chunk]
        for q in Q:
            best = min(best, float(np.sqrt(((P - q) ** 2).sum(1).min())))
    return best


def arm_metrics(cam, occ_fr=None):
    """occ_fr: optional array (n,2) of (file, rank) of sampled pieces -> share of pieces >50% behind the arm."""
    out = {}
    for name in armgeom.POSES:
        V, F = MESH[name]
        D = armgeom.depth_image(V, F, cam)
        H = armgeom.squares_hidden(D, cam)
        out[name] = dict(sq_hidden_share=float(H.mean()), sq_hidden_gt50=float((H > 0.5).mean()), grid=H.round(2).tolist())
        if occ_fr is not None:
            out[name]["piece_arm_hidden_gt50"] = float((H[occ_fr[:, 1], occ_fr[:, 0]] > 0.5).mean())
        out[name]["lens_to_arm_mm"] = float(cKDTree(MESH[name][0]).query(cam.C)[0])
    out["lens_to_swept_mm"] = float(min_dist(cam.C[None]))
    # the stand under the lens: a vertical pole from the table to the lens (a boom sticking toward the board would be closer to the arm)
    pole = np.c_[np.full(41, cam.C[0]), np.full(41, cam.C[1]), np.linspace(0, cam.C[2], 41)]
    out["pole_to_swept_mm"] = float(min_dist(pole))
    return out


def init():
    global SWEPT
    for n in armgeom.POSES:
        q, j = armgeom.pose_q(n)
        MESH[n] = armgeom.arm_mesh(q, j)
    SWEPT = armgeom.swept_points()[0].astype(np.float32)


def task(args):
    g, sweep = args
    cam, _, _ = place(g["elev"], g["az"], top_mm=g["king_mm"], dist=g["dist"])
    d = np.load(Path(sweep) / (g["name"] + ".npz"))
    fr = np.c_[d["f"], d["r"]]
    return g["name"], arm_metrics(cam, fr)


if __name__ == "__main__":
    sweep, out = sys.argv[1], sys.argv[2]
    rows = [json.loads(l) for l in open(Path(sweep) / "index.jsonl")]
    with Pool(int(sys.argv[3]) if len(sys.argv) > 3 else 6, initializer=init) as pool:
        res = dict(pool.imap_unordered(task, [(g, sweep) for g in rows]))
    init()
    res["kripner"] = arm_metrics(Cam(KRIPNER["t"], KRIPNER["look_at"]))
    json.dump(res, open(out, "w"))
    print(len(res))
