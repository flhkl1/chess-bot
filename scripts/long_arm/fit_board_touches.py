#!/usr/bin/env python3
"""Fit the long arm's joint offsets + the chess board's pose in the robot frame from teleop touches (record_long + long_probe stills).

Same model as ik_chess/real/fit_touch_offsets.py (the 2026-11-21 sheet fit), with the BOARD as the touched object:
  jaw-tip = FK(q + delta) + R_gripper @ [0, 0, dtool]  ==  T_robot<-board @ point(label)
Unknowns: delta for shoulder_lift, elbow_flex, wrist_flex (shoulder_pan is absorbed by the board's yaw), dtool (mm along the gripper axis:
the touched point is the jaw end, not the planner's TCP), the board's 6-DoF pose. Soft priors: the board lies flat (tilt), optionally its top
height. Board frame: origin at the playing-area corner of a1, x along the files (a -> h), y along the ranks (1 -> 8), z up, mm; a label is a
corner ("a1", "h8": the playing-area corner OF that corner square) or "c:e4" (a square centre).

  python scripts/long_arm/fit_board_touches.py runs/long_touch_1934/stills.json --config calib/ik_real_long.json \\
      --touch a1=0:13 h1=0:15 h8=0:17 a8=0:20 c:e4=1:6 c:d5=1:7 ... [--top-mm 16.8] [--write]
--write: calib/board_model_long.json (corners in the runner's robot frame) and calib/joint_residual_long.json (joint_residual_deg units).
Run with the ik-real venv and PYTHONPATH empty (VLA_CHESS set for the units bridge).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
from real import paths  # noqa: E402,F401
from real.boardlayout import default_board_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.driver import Units  # noqa: E402
from real.twin import Twin  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
FIT = {"lift": 1, "elbow": 2, "wflex": 3}
CORNER_SQ = {"a1": (0, 0), "h1": (8, 0), "h8": (8, 8), "a8": (0, 8)}      # playing-area corners in squares (files, ranks)


def board_point(label, sq):
    if label.startswith("c:"):
        f, r = ord(label[2]) - ord("a"), int(label[3]) - 1
        return np.array([(f + 0.5) * sq, (r + 0.5) * sq, 0.0])
    fx, ry = CORNER_SQ[label]
    return np.array([fx * sq, ry * sq, 0.0])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stills_json")
    ap.add_argument("--config", default=str(ROOT / "calib" / "ik_real_long.json"))
    ap.add_argument("--touch", nargs="+", required=True, metavar="LABEL=EP:STILL")
    ap.add_argument("--square-mm", type=float, default=27.25)
    ap.add_argument("--tilt-sigma-deg", type=float, default=1.0, help="soft prior: the board lies flat within this (None-like: 0 = off)")
    ap.add_argument("--top-mm", type=float, default=None, help="soft prior on the board top's height above the table (robot frame z), mm")
    ap.add_argument("--top-sigma-mm", type=float, default=3.0)
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)

    stills = {(r["episode"], r["still"]): r for r in json.loads(Path(a.stills_json).read_text())["stills"]}
    labels, states = [], []
    for spec in a.touch:
        lab, key = spec.split("=")
        ep, st = (int(v) for v in key.split(":"))
        labels.append(lab)
        states.append(stills[(ep, st)]["state_deg"])
    cfg = Config.load(a.config)
    tw = Twin(cfg, default_board_model())
    units = Units.from_config(cfg)
    names = [f"{m}.pos" for m in JOINTS + ["gripper"]]
    Q = np.array([units.from_lerobot(dict(zip(names, s)))[:5] for s in states])
    A = np.array([board_point(l, a.square_mm) for l in labels])
    fitn = ["lift", "elbow", "wflex", "tool"]
    nj = len(fitn)

    def tips(p):
        d = np.zeros(5)
        for k, n in enumerate(fitn[:3]):
            d[FIT[n]] = p[k]
        out = []
        for q in Q:
            pos, R = tw.kin.fk(q + d)
            out.append(pos * 1000.0 + R[:, 2] * p[3])
        return np.array(out)

    def pose(x):
        return Rotation.from_rotvec(x[nj:nj + 3]).as_matrix(), x[nj + 3:nj + 6]

    def resid(x, idx=None, joints=True):
        P = tips(x[:nj] if joints else np.zeros(nj))
        R, t = pose(x)
        r = P - (A @ R.T + t)
        r = (r if idx is None else r[idx]).ravel()
        if a.tilt_sigma_deg:
            n = R @ [0, 0, 1.0]
            r = np.r_[r, np.degrees(np.arccos(np.clip(n[2], -1, 1))) / a.tilt_sigma_deg]
        if a.top_mm is not None:
            r = np.r_[r, (t[2] - a.top_mm) / a.top_sigma_mm]
        return r

    def solve(idx=None, joints=True):
        s = np.arange(len(labels)) if idx is None else idx
        P0 = tips(np.zeros(nj))
        # start: a rigid (Kabsch) fit of the board points to the uncorrected tips
        ca, cp = A[s].mean(0), P0[s].mean(0)
        U, _, Vt = np.linalg.svd((A[s] - ca).T @ (P0[s] - cp))
        D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
        R0 = Vt.T @ D @ U.T
        x0 = np.r_[np.zeros(nj), Rotation.from_matrix(R0).as_rotvec(), cp - R0 @ ca]
        lo = np.r_[[-0.35] * 3, -60.0, [-np.inf] * 6]
        hi = np.r_[[0.35] * 3, 60.0, [np.inf] * 6]
        if not joints:
            lo[:nj], hi[:nj] = -1e-9, 1e-9
        return least_squares(lambda x: resid(x, s, joints), x0, bounds=(lo, hi), x_scale="jac").x

    def report(x, tag, show=False, joints=True):
        P = tips(x[:nj] if joints else np.zeros(nj))
        R, t = pose(x)
        r = P - (A @ R.T + t)
        e = np.linalg.norm(r, axis=1)
        if show:
            for l, v, ee in zip(labels, r, e):
                print(f"   {l:5s} residual x,y,z {np.round(v, 1)}  |{ee:.1f}| mm")
        print(f"{tag}: rms {np.sqrt((e ** 2).mean()):.1f} mm, max {e.max():.1f} mm")
        return e

    x_rig = solve(joints=False)
    report(x_rig, "board pose only, no joint offsets", joints=False)
    x = solve()
    report(x, "with joint offsets + tool          ", show=True)
    loo = []
    for k in range(len(labels)):
        s = np.array([j for j in range(len(labels)) if j != k])
        xk = solve(s)
        P = tips(xk[:nj]); R, t = pose(xk)
        loo.append(float(np.linalg.norm(P[k] - (R @ A[k] + t))))
    print("leave-one-out (mm): " + " ".join(f"{l}:{v:.1f}" for l, v in zip(labels, loo)) + f"   median {np.median(loo):.1f}")

    obs = {n: 0.0 for n in names}
    base = units.from_lerobot(obs)
    res = {}
    for k, n in enumerate(fitn[:3]):
        j = FIT[n]
        u1 = Units(units.bridge.ours, units.bridge.theirs, {JOINTS[j]: 1.0})
        slope = (u1.from_lerobot(obs) - base)[j]
        res[JOINTS[j]] = round(float(x[k] / slope), 3)
        print(f"  {JOINTS[j]:13s} offset {np.degrees(x[k]):+6.2f} deg (model) -> joint_residual_deg {res[JOINTS[j]]:+.2f}")
    print(f"  touched point: {x[3]:+.1f} mm along the gripper axis from the TCP site")
    R, t = pose(x)
    corners = {c: (R @ board_point(c, a.square_mm) + t).tolist() for c in CORNER_SQ}
    n = R @ [0, 0, 1.0]
    f = R @ [1, 0, 0]
    rk = R @ [0, 1, 0]
    print(f"  board: a1 corner {np.round(corners['a1'], 1)}, top z {t[2]:.1f} mm, tilt {np.degrees(np.arccos(np.clip(n[2], -1, 1))):.2f} deg, "
          f"rank 8 near edge {min(corners['a8'][1], corners['h8'][1]) - 38.8:.0f} mm from the pan axis (along y)")
    if a.write:
        bm = json.loads((ROOT / "calib" / "board_model.json").read_text())        # the field layout of a measured model (values replaced below)
        bm.update(corners_mm=corners, corner_sigma_mm={}, square_mm=a.square_mm, playing_area_mm=8 * a.square_mm, top_surface_z_mm=float(np.mean([c[2] for c in corners.values()])),
                  normal=n.tolist(), yaw_deg=float(np.degrees(np.arctan2(f[1], f[0]))), center_mm=(R @ [4 * a.square_mm, 4 * a.square_mm, 0] + t).tolist(),
                  origin_mm=corners["a1"], files_dir=f.tolist(), ranks_dir=rk.tolist(), frame="robot_base", method="long_touch_fit", border_mm=None,
                  views_used=[], reproj_rms_px={}, notes={"source": f"teleop touches {a.stills_json}: {' '.join(a.touch)} (scripts/long_arm/fit_board_touches.py)",
                                                          "leave_one_out_median_mm": round(float(np.median(loo)), 1), "tool_mm": round(float(x[3]), 1)})
        (ROOT / "calib" / "board_model_long.json").write_text(json.dumps(bm, indent=1) + "\n")
        res["_comment"] = (f"Jack's LONG follower: fitted with the board pose from teleop touches ({a.stills_json}; leave-one-out median {np.median(loo):.1f} mm) by "
                           "scripts/long_arm/fit_board_touches.py. Never apply the stock rig's calib/joint_residual_deg.json to the long arm.")
        (ROOT / "calib" / "joint_residual_long.json").write_text(json.dumps(res, indent=1) + "\n")
        print("WROTE calib/board_model_long.json and calib/joint_residual_long.json")


if __name__ == "__main__":
    main()
