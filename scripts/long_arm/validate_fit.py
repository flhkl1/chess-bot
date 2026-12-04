#!/usr/bin/env python3
"""Independent check of scripts/long_arm/fit_kinematics.py (read-only use of its model): observability and held-out tests on a wrist-board sweep.

  python scripts/long_arm/validate_fit.py runs/<sweep> [--touches stills.json] [--out report.json]

Run it against the config the sweep was RECORDED with (the looks store joints already mapped through that config's joint residuals; the fit's
`--write` changes the config, so re-running the fit on the written config is not the same problem).

Reports (camera-only unless --touches is given):
 1. observability: Jacobian of the data residuals at the optimum, scaled by the fit's prior sigmas; singular values, the posterior std of each
    parameter with and without the priors, and the weakest directions' loadings.
 2. leave-one-height-out and leave-one-look-out: fit on the rest, score the held-out looks in px and in mm on the board plane (px * z / fx).
 3. stability of the parameters that decide where the board is in the robot frame (board dx/dy/dz, mount translation) across the folds.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fit_kinematics as FK  # noqa: E402
from fit_kinematics import NAMES, SIG, residuals  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402


def setup(cfg_path):
    cfg = FK.Config.load(cfg_path)
    bm = FK.load_model(cfg.board_model)
    wb = FK.WristBoard(FK.Twin(cfg, FK.default_board_model()), cfg, bm)
    C = np.asarray(bm.center_mm, float) / 1000.0
    return cfg, bm, wb, C


def fit(looks, sel, wb, bm, C, touches=()):
    return least_squares(lambda p: residuals(p, looks, wb, bm, C, 1.0, sel, touches), np.zeros(len(NAMES)), loss="soft_l1", f_scale=2.0, x_scale=SIG)


def data_resid(p, looks, wb, bm, C, sel, touches=()):
    return residuals(p, looks, wb, bm, C, 0.0, sel, touches)[:-len(p)]


def jac(p, looks, wb, bm, C, sel, touches=()):
    h = SIG * 1e-3
    cols = []
    for i in range(len(p)):
        d = np.zeros(len(p))
        d[i] = h[i]
        cols.append((data_resid(p + d, looks, wb, bm, C, sel, touches) - data_resid(p - d, looks, wb, bm, C, sel, touches)) / (2 * h[i]))
    return np.stack(cols, 1)


def mm_per_px(looks, wb, sel):
    z = [np.median(FK.RF.project_points(wb.cam_pose(np.asarray(lk["q"], float)), wb.K,
                                        np.array([FK.board_point(wb.bm, f, r) for f, r in np.array(lk["corners"], float)[:, :2]]))[1])
         for k, lk in enumerate(looks) if k in sel]
    return float(np.median(z) / wb.K[0, 0] * 1000.0)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--config", default=str(FK.ROOT / "calib" / "ik_real_long.json"))
    ap.add_argument("--touches", default=None)
    ap.add_argument("--touch", nargs="*", default="a1=0:13 h1=0:15 h8=0:17 a8=0:20 c:e4=1:6 c:d5=1:7 c:b2=1:8 c:g2=1:12 c:b7=1:13 c:g7=1:18".split())
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    cfg, bm, wb, C = setup(a.config)
    wb.bm = bm
    looks = FK.load_looks(a.runs)
    touches = FK.load_touches(cfg, a.touches, a.touch) if a.touches else []
    allk = set(range(len(looks)))
    heights = sorted({round(lk["height_m"], 3) for lk in looks})
    print(f"{len(looks)} looks, {sum(len(l['corners']) for l in looks)} corners, heights {heights}, {len(touches)} touches")
    rep = {}

    f = fit(looks, allk, wb, bm, C, touches)
    rms = lambda r: float(np.sqrt(np.mean(r ** 2)))
    print(f"full fit: {rms(data_resid(f.x, looks, wb, bm, C, allk, touches)):.2f} px rms (data only incl. touch 'pixels')")
    rep["full"] = dict(zip(NAMES, f.x.tolist()))

    # 1. observability
    J = jac(f.x, looks, wb, bm, C, allk, touches) / 1.0
    Js = J * SIG                                    # one prior-sigma step per column
    sv = np.linalg.svd(Js, compute_uv=False)
    sigma_px = 2.0
    H = J.T @ J / sigma_px ** 2
    cov_data = np.linalg.pinv(H, rcond=1e-9)
    cov_post = np.linalg.inv(H + np.diag(1 / SIG ** 2))
    U, S, Vt = np.linalg.svd(Js, full_matrices=False)
    print("singular values of the data Jacobian (px per prior-sigma):", np.round(S, 2).tolist())
    unit = lambda n, v: (np.degrees(v) if n.startswith(("dq", "w_", "b_yaw", "b_t")) and n != "dtool" else v * 1000)
    print(f"{'param':8s} {'prior sd':>9s} {'post sd':>9s} {'data-only sd':>13s}  (deg or mm)")
    obs = {}
    for i, n in enumerate(NAMES):
        pr, po, da = unit(n, SIG[i]), unit(n, np.sqrt(cov_post[i, i])), unit(n, np.sqrt(max(cov_data[i, i], 0)))
        obs[n] = dict(prior_sd=float(pr), post_sd=float(po), data_only_sd=float(da), pinned_fraction=float(1 - po / pr))
        print(f"{n:8s} {pr:9.3f} {po:9.3f} {da:13.3f}  pinned {100 * (1 - po / pr):4.0f}%")
    weak = []
    for k in range(1, 5):
        v = Vt[-k]
        top = np.argsort(-np.abs(v))[:5]
        weak.append(dict(s=float(S[-k]), loads={NAMES[i]: round(float(v[i]), 2) for i in top}))
        print(f"weak direction {k}: sv {S[-k]:.3f} px/sigma:", weak[-1]["loads"])
    rep["observability"] = dict(singular_values=S.tolist(), params=obs, weak_directions=weak)

    # 2. held-out
    folds = {f"height_{h * 1000:.0f}": {k for k, lk in enumerate(looks) if round(lk["height_m"], 3) == h} for h in heights}
    folds.update({f"look_{k}": {k} for k in range(len(looks))})
    res = {}
    P = {}
    for name, held in folds.items():
        train = allk - held
        g = fit(looks, train, wb, bm, C, touches)
        P[name] = g.x
        r0 = data_resid(np.zeros(len(NAMES)), looks, wb, bm, C, held)
        r1 = data_resid(g.x, looks, wb, bm, C, held)
        mm = mm_per_px(looks, wb, held)
        res[name] = dict(n=len(held), px_before=rms(r0), px_after=rms(r1), mm_after=rms(r1) * mm, mm_per_px=mm)
        if not name.startswith("look_"):
            print(f"leave out {name}: held-out {rms(r0):.2f} -> {rms(r1):.2f} px = {rms(r1) * mm:.1f} mm at the board (x{mm:.2f} mm/px)")
    lk_ = [v["px_after"] for k, v in res.items() if k.startswith("look_")]
    lm_ = [v["mm_after"] for k, v in res.items() if k.startswith("look_")]
    print(f"leave-one-look-out: median {np.median(lk_):.2f} px / {np.median(lm_):.1f} mm, worst {np.max(lk_):.2f} px / {np.max(lm_):.1f} mm")
    rep["heldout"] = res

    # 3. stability of board / mount / joint offsets across folds
    print("fold-to-fold spread (std over leave-one-look-out fits, deg or mm) vs the full fit:")
    X = np.array([P[k] for k in P if k.startswith("look_")])
    spread = {}
    for i, n in enumerate(NAMES):
        spread[n] = dict(full=float(unit(n, f.x[i])), loo_std=float(unit(n, X[:, i].std())),
                         h75_only=float(unit(n, P[f"height_110"][i])) if "height_110" in P else None,
                         h110_only=float(unit(n, P[f"height_75"][i])) if "height_75" in P else None)
        print(f"  {n:8s} full {spread[n]['full']:8.2f}  loo sd {spread[n]['loo_std']:6.2f}  fit on 75 only {spread[n]['h75_only']}  fit on 110 only {spread[n]['h110_only']}")
    rep["stability"] = spread
    if a.out:
        Path(a.out).write_text(json.dumps(rep, indent=1))
        print("wrote", a.out)


if __name__ == "__main__":
    main()
