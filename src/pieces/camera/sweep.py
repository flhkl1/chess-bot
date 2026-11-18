"""Sweep camera placements over the sampled positions. One task = one placement (all positions).
python sweep.py --out DIR [--elevs 15:90:5] [--azs 0,45,...] [--king 63] [--dist-factors 1.0] [--n-pos 300] [--procs 8]
Per placement writes DIR/p_<elev>_<az>_<kf>_<king>.npz with per-piece arrays and DIR/index.jsonl with geometry."""
import argparse
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from fit import CENTRE, place, prism
from geom import BOARD_TOP, CELL, F, H, K, W, board_corners_px, pose_from_corners, uv_to_world
from render import build_scene, occlusion

CODE = {c: i for i, c in enumerate("PNBRQK")}
POS = None


def geometry(cam, dist):
    p, _ = cam.proj(uv_to_world(np.array([3, 4, 4, 3.0]), np.array([3, 3, 4, 4.0])))
    px_centre = float(np.sqrt(abs((p[1] - p[0])[0] * (p[3] - p[0])[1] - (p[1] - p[0])[1] * (p[3] - p[0])[0])))          # sqrt of area of a centre square
    row = lambda v: float(np.linalg.norm(np.diff(cam.proj(uv_to_world(np.array([3.5, 4.5]), np.array([v, v])))[0], axis=0)))  # noqa
    e, a = pose_from_corners(board_corners_px(cam), W, H, F)
    C = cam.C
    return dict(elev_pose=e, az_pose=a, tilt=float(np.degrees(np.arcsin(-cam.R[2, 2]))), dist=float(dist),
                lens_xyz=[float(x) for x in C], height_above_table=float(C[2]),
                height_above_board=float(C[2] - BOARD_TOP), offset_from_board_centre=float(np.hypot(C[0], C[1] - 238.0)),
                px_per_sq_centre=px_centre, px_per_sq_near=row(0.5), px_per_sq_far=row(7.5))


def run(task):
    elev, az, kf, king, n_pos, outdir = task
    P = POS[:n_pos]
    r = place(elev, az, top_mm=king)
    if r is None:
        return None
    cam0, d0, ok = r
    cam, dist, ok = place(elev, az, top_mm=king, dist=d0 * kf)
    cols = {k: [] for k in ("pos", "type", "white", "vis", "head", "base", "area", "f", "r")}
    for pi, pos in enumerate(P):
        items = build_scene([tuple(p) for p in pos["pieces"]], king)
        for it, o in zip(items, occlusion(items, cam, K)):
            for k, v in (("pos", pi), ("type", CODE[it["ch"].upper()]), ("white", it["ch"].isupper()), ("vis", o["vis"]),
                         ("head", o["head"]), ("base", o["base"]), ("area", o["area"]), ("f", it["f"]), ("r", it["r"])):
                cols[k].append(v)
    name = f"p_{elev:g}_{az:g}_{kf:g}_{king:g}"
    np.savez_compressed(Path(outdir) / f"{name}.npz", **{k: np.array(v, dtype=np.float32 if k in ("vis", "head", "base") else np.int32) for k, v in cols.items()})
    g = geometry(cam, dist)
    g.update(name=name, elev=elev, az=az, dist_factor=kf, king_mm=king, in_frame=bool(ok), n_pos=len(P))
    return g


def rng_(s):
    a, b, c = (float(x) for x in s.split(":"))
    return list(np.arange(a, b + 1e-9, c))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--elevs", default="15:90:5")
    ap.add_argument("--azs", default="0,45,90,135,180,225,270,315")
    ap.add_argument("--king", type=float, default=63.0)
    ap.add_argument("--dist-factors", default="1.0")
    ap.add_argument("--n-pos", type=int, default=300)
    ap.add_argument("--procs", type=int, default=8)
    a = ap.parse_args()
    POS = json.load(open("results/pieces/camera/positions.json"))
    Path(a.out).mkdir(parents=True, exist_ok=True)
    tasks = [(e, float(az), float(kf), a.king, a.n_pos, a.out) for e in rng_(a.elevs) for az in a.azs.split(",") for kf in a.dist_factors.split(",")]
    with Pool(a.procs) as pool, open(Path(a.out) / "index.jsonl", "a") as fo:
        for g in pool.imap_unordered(run, tasks):
            if g:
                fo.write(json.dumps(g) + "\n")
                fo.flush()
                print(g["name"], f"h={g['height_above_table']:.0f} px/sq={g['px_per_sq_centre']:.0f}", flush=True)
