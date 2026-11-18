"""Monte Carlo study for board_geometry. python run_geometry_mc.py --n 200 --out results/board_geometry"""
import argparse, json, time
from pathlib import Path
import numpy as np
from board_geometry_sim import *

SQ = (30.9, 45.0, 50.0, 57.0)
CAL = {"ideal": (0, 0, 0), "good (0.1deg, 1mm, 0.3%f)": (0.1, 1, 0.003), "typical (0.3deg, 3mm, 0.5%f)": (0.3, 3, 0.005), "poor (0.6deg, 6mm, 1%f)": (0.6, 6, 0.01)}
THICK = 15.0


def rig(sq):
    k = max(1.0, sq / 30.9)
    c = (116, 238)
    ov = make_cam("overhead", (116, 31 * 1 + 0, 392 * k), (116, 220, -34 * 0), 74.9, dist=(-0.44, 0.2, 0, 0, 0))
    ov = make_cam("overhead", (116, 31, 392 * k), (116, 220, 0), 74.9, dist=(-0.44, 0.2, 0, 0, 0))
    dg = diagonal_cam(board_xy=c, side=(1, -1), dist_mm=450 * k, elev_deg=45, hfov=80)
    return ov, dg


def visible(cam, X, margin=15):
    uv = cam.project(X)
    return np.all((uv[:, 0] > margin) & (uv[:, 0] < 1280 - margin) & (uv[:, 1] > margin) & (uv[:, 1] < 720 - margin))


def run(n, noise, seed=0):
    rng = np.random.default_rng(seed)
    rows = []
    for sq in SQ:
        ov, dg = rig(sq)
        for cal, (rd, tm, fr) in CAL.items():
            done = tries = 0
            while done < n:
                tries += 1
                p = random_board(rng, sq, spread=(60, 40), thick=THICK)
                X = corners_from_params(p)
                if not (visible(ov, X) and visible(dg, X)):
                    if tries > 50 * n: break
                    continue
                done += 1
                fit_cams = [perturb_extrinsics(c, rd, tm, rng, fr) for c in (ov, dg)]
                for method, idx, zp in (("two_view", [0, 1], THICK), ("overhead_only", [0], THICK), ("diagonal_only", [1], THICK),
                                         ("overhead_only z+5mm", [0], THICK + 5), ("diagonal_only z+5mm", [1], THICK + 5)):
                    r = evaluate(p, [ov, dg] if len(idx) == 2 else [ov, dg][idx[0]:idx[0] + 1],
                                 [fit_cams[i] for i in idx], rng, noise, z_prior=zp)
                    rows.append(dict(sq=sq, cal=cal, method=method, noise=noise, corner=float(np.mean(r['corner_err'])),
                                     corner_max=float(np.max(r['corner_err'])), xy=float(np.mean(r['corner_xy'])),
                                     sq_err=float(r['sq_err']), yaw=float(abs(r['yaw_err'])), z=float(abs(r['z_err'])),
                                     pred_sigma=float(np.mean([np.linalg.norm(v) for v in r['model'].corner_sigma_mm.values()]))))
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--noise", type=float, nargs="+", default=[1.0])
    ap.add_argument("--out", default="results/board_geometry")
    a = ap.parse_args()
    t = time.time()
    rows = []
    for nz in a.noise:
        rows += run(a.n, nz)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    json.dump(rows, open(Path(a.out) / "mc_rows.json", "w"))
    print(len(rows), "rows", time.time() - t, "s")
