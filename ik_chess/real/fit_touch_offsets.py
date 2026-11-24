"""Fit joint offsets + the sheet's pose in the robot frame from free-drive touches (touch_live.py CSV).

Model: jaw-tip position = FK(q + delta) + R_gripper @ [0, 0, dtool]; it must equal T_robot<-sheet @ corner(label).
Unknowns: delta for shoulder_lift, elbow_flex, wrist_flex (rad; shoulder_pan is a pure rotation about the base
axis, which the sheet pose absorbs, so it is fixed at 0), dtool (mm along the gripper axis: the touched point is the
jaw end, not the planner's TCP site), and the 6-DoF sheet pose. Reports residuals, leave-one-out errors and the
offsets as `joint_residual_deg` values (Kripner's degrees, the units of calib/joint_residual_deg.json).

  python ik_chess/real/fit_touch_offsets.py calib/touches_live.csv --square_mm 28.43 [--write]
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.boardlayout import default_board_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.driver import Units  # noqa: E402
from real.twin import Twin  # noqa: E402
from board_geometry import rigid_fit  # noqa: E402
from calib_charuco import make_board  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--square_mm", type=float, required=True)
    ap.add_argument("--config", default=None)
    ap.add_argument("--fit", default="lift,elbow,wflex,tool", help="subset of lift,elbow,wflex,roll,tool")
    ap.add_argument("--tilt_sigma_deg", type=float, default=None,
                    help="soft prior: the sheet lies flat (normal = robot -z) within this many degrees; None = free")
    ap.add_argument("--jaw_sigma_deg", type=float, default=None,
                    help="soft prior: the jaw was held vertical within this many degrees at each touch; None = off")
    ap.add_argument("--drop", default="", help="comma-separated labels to leave out")
    ap.add_argument("--write", action="store_true", help="write calib/joint_residual_deg.json and calib/sheet_to_robot.json")
    a = ap.parse_args()

    cfg = Config.load(a.config)
    tw = Twin(cfg, default_board_model())
    C = np.asarray(make_board(a.square_mm).getChessboardCorners(), float)
    drop = {int(v) for v in a.drop.split(",") if v}
    rows = [r for r in csv.DictReader(open(a.csv)) if int(r["label"]) not in drop]
    lab = np.array([int(r["label"]) for r in rows])
    Q = np.array([[float(r[f"q{i}"]) for i in range(5)] for r in rows])
    A = C[lab]
    names = [s for s in a.fit.split(",") if s]
    jidx = {"lift": 1, "elbow": 2, "wflex": 3, "roll": 4}

    def tips(p):
        d = np.zeros(5)
        for k, n in enumerate(names):
            if n in jidx:
                d[jidx[n]] = p[k]
        dtool = p[names.index("tool")] if "tool" in names else 0.0
        out = []
        for q in Q:
            pos, R = tw.kin.fk(q + d)
            out.append(pos * 1000.0 + R[:, 2] * dtool)
        return np.array(out)

    nj = len(names)

    def resid(x, idx=None):
        p, rv, t = x[:nj], x[nj:nj + 3], x[nj + 3:]
        P = tips(p)
        W = A @ Rotation.from_rotvec(rv).as_matrix().T + t
        r = P - W
        r = (r if idx is None else r[idx]).ravel()
        if a.jaw_sigma_deg:
            d = np.zeros(5)
            for k, nm in enumerate(names):
                if nm in jidx:
                    d[jidx[nm]] = p[k]
            for q in (Q if idx is None else Q[idx]):
                _, Rg = tw.kin.fk(q + d)
                r = np.r_[r, np.degrees(np.arccos(np.clip(Rg[2, 2], -1, 1))) / a.jaw_sigma_deg]
        if a.tilt_sigma_deg:
            n = Rotation.from_rotvec(rv).as_matrix() @ [0, 0, 1.0]
            tilt = np.degrees(np.arccos(np.clip(-n[2], -1, 1)))
            r = np.r_[r, tilt / a.tilt_sigma_deg]          # 1 sigma ~ 1 mm of touch error
        return r

    def solve(idx=None, joints=True):
        P0 = tips(np.zeros(nj))
        s = np.arange(len(lab)) if idx is None else idx
        T0 = rigid_fit(A[s], P0[s])
        x0 = np.r_[np.zeros(nj), Rotation.from_matrix(T0[:3, :3]).as_rotvec(), T0[:3, 3]]
        if not joints:
            return x0
        lo = np.r_[[-0.35 if n != "tool" else -40 for n in names], [-np.inf] * 6]
        hi = np.r_[[0.35 if n != "tool" else 40 for n in names], [np.inf] * 6]
        return least_squares(lambda x: resid(x, s), x0, bounds=(lo, hi), x_scale="jac").x

    def report(x, tag):
        r = resid(x, np.arange(len(lab)))[:3 * len(lab)].reshape(-1, 3)
        e = np.linalg.norm(r, axis=1)
        if tag.startswith("with"):
            for l, v in zip(lab, r):
                print(f"     touch {l:2d}: residual (robot x,y,z) {np.round(v, 1)}")
        print(f"{tag}: rms {np.sqrt((e ** 2).mean()):.2f} mm, max {e.max():.2f} mm  per touch "
              + " ".join(f"{l}:{v:.1f}" for l, v in zip(lab, e)))
        return e

    x_rigid = solve(joints=False)
    report(x_rigid, "rigid only (no offsets)  ")
    x = solve()
    report(x, "with offsets             ")
    loo = []
    for k in range(len(lab)):
        s = np.array([j for j in range(len(lab)) if j != k])
        xk = solve(s)
        loo.append(np.linalg.norm(resid(xk, np.arange(len(lab)))[:3 * len(lab)].reshape(-1, 3)[k]))
    print("leave-one-out (mm): " + " ".join(f"{l}:{v:.1f}" for l, v in zip(lab, loo)), f" median {np.median(loo):.1f}")

    # offsets -> Kripner degrees (joint_residual_deg units), by finite differences through the unit bridge
    units = Units.from_config(cfg)
    obs = {f"{m}.pos": 0.0 for m in JOINTS + ["gripper"]}
    base = units.from_lerobot(obs)
    res_deg = {}
    for k, n in enumerate(names):
        if n not in jidx:
            continue
        j = jidx[n]
        u1 = Units(units.bridge.ours, units.bridge.theirs, {JOINTS[j]: 1.0})
        slope = (u1.from_lerobot(obs) - base)[j]           # model rad per residual degree
        res_deg[JOINTS[j]] = float(x[k] / slope)
        print(f"  {JOINTS[j]:13s} offset {np.degrees(x[k]):+6.2f} deg (model) -> joint_residual_deg {res_deg[JOINTS[j]]:+6.2f}")
    if "tool" in names:
        print(f"  touched point is {x[names.index('tool')]:+.1f} mm along the gripper axis from the TCP site")
    R = Rotation.from_rotvec(x[nj:nj + 3]).as_matrix()
    T = np.eye(4); T[:3, :3], T[:3, 3] = R, x[nj + 3:]
    n = R @ [0, 0, 1.0]
    print(f"sheet: origin {np.round(T[:3, 3], 1)} mm, normal {np.round(n, 3)} (tilt {np.degrees(np.arccos(abs(n[2]))):.1f} deg)")
    if a.write:
        root = Path(cfg.joint_residual).parent
        Path(cfg.joint_residual).write_text(json.dumps({**{k: round(v, 3) for k, v in res_deg.items()},
                                                        "_comment": f"fitted from {a.csv} touches by fit_touch_offsets.py"}, indent=1))
        (root / "sheet_to_robot.json").write_text(json.dumps({
            "T_robot_sheet": T.tolist(), "square_mm": a.square_mm, "touch_csv": a.csv, "fit": names,
            "params": {n: float(v) for n, v in zip(names, x[:nj])}, "loo_mm": [float(v) for v in loo]}, indent=1))
        print("wrote", cfg.joint_residual, "and", root / "sheet_to_robot.json")


if __name__ == "__main__":
    main()
