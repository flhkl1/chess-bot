"""Offline converters for the LONG follower's first real session (tracked in #407). They read recordings; they never open a serial port, a camera or lerobot.

  board     board_base.json  (output of `long_probe.py touch`, PR #402: the 4 playing-area corner touches a1 h1 h8 a8, tool tip, arm BASE frame, mm)
            -> a board_model.json (src/robot/board_geometry.BoardModel) in the RUNNER's robot frame (x right, y forward, origin at the arm base, z up from the table).
  residual  stills.json (output of `long_probe.py stills`: held poses, follower degrees) + targets.json + board_model.json + the follower's calibration
            -> a joint_residual_deg.json for the long follower ONLY (never the stock rig's file): per-joint degrees in the units `Units.from_config` applies.

Frames: kin_tools.Arm (src/robot/arms/leader_stock) has x forward, y left, origin at the base (pan axis at x = +38.8 mm), z up from the base plane; the runner has x right, y forward, origin at the base too (pan axis at y = +38.8 mm),
z up from the TABLE (`arm_raise_mm` higher than the base plane). `kin_to_robot` is the one place that maps them, and is tested against the runner's own twin (tests/test_long_calib_convert.py).

NOT real data: the tests use synthetic traces of the same format. Every output carries a `_comment` naming its source; a file made from synthetic input must never be used on the arm.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from . import paths  # noqa: F401

LS = Path(__file__).resolve().parents[2] / "src" / "robot" / "arms" / "leader_stock"
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
CORNERS = ("a1", "h1", "h8", "a8")


def kin_to_robot(p_kin, arm_raise_m=0.0):
    """kin_tools base frame (x forward, y left, z up from the base plane, m) -> runner robot frame (x right, y forward, z up from the table, m). Both have their origin at the arm's BASE (the pan axis
    is 38.8 mm in front of it, at y = +0.0388 in both); only the axes turn and z gains the layout's `arm_raise`. Checked against the runner's twin (tests/test_long_calib_convert.py)."""
    p = np.asarray(p_kin, float)
    return np.array([-p[1], p[0], p[2] + arm_raise_m])


# ------------------------------------------------------------------------------------------------ 1. corner touches -> board_model.json
def board_model_from_touch(board_base: dict, arm_raise_mm: float, method="long_touch") -> dict:
    """board_base: {origin_mm (a1 corner), ex (files a->h), ey (ranks 1->8), ez, sq_mm, size_mm [a, b]} in the kin_tools base frame (long_probe.board_from_corners). Returns a BoardModel dict."""
    o = np.array(board_base["origin_mm"], float)
    ex, ey = np.array(board_base["ex"], float), np.array(board_base["ey"], float)
    a, b = (float(v) for v in board_base["size_mm"])
    to_r = lambda p: kin_to_robot(np.asarray(p, float), arm_raise_mm)      # noqa: E731
    corners = {"a1": to_r(o), "h1": to_r(o + a * ex), "h8": to_r(o + a * ex + b * ey), "a8": to_r(o + b * ey)}
    c = 0.5 * (corners["a1"] + corners["h8"])
    f = (corners["h1"] - corners["a1"]); f /= np.linalg.norm(f)
    r = (corners["a8"] - corners["a1"]); r /= np.linalg.norm(r)
    n = np.cross(f, r)
    n = n / np.linalg.norm(n)
    if n[2] < 0:
        raise ValueError("corners are mirrored (files x ranks points down): touch a1, h1, h8, a8 in that order")
    z = float(np.mean([v[2] for v in corners.values()]))
    return dict(corners_mm={k: v.tolist() for k, v in corners.items()}, corner_sigma_mm={}, square_mm=float(board_base["sq_mm"]), top_surface_z_mm=z,
                normal=n.tolist(), yaw_deg=float(np.degrees(np.arctan2(f[1], f[0]))), center_mm=c.tolist(), files_dir=f.tolist(), ranks_dir=r.tolist(),
                views_used=[], reproj_rms_px={}, method=method, border_mm=None, frame="robot_base",
                notes={"source": "corner touches of the playing area with the tool tip (long_probe touch); corner residual mm: %.2f" % board_base.get("residual_mm", float("nan")),
                       "arm_raise_mm": arm_raise_mm})


# ------------------------------------------------------------------------------------------------ 2. hover / touch poses -> long-arm joint residuals
def _kin():
    sys.path.insert(0, str(LS))
    import kin_tools
    return kin_tools.long_arm()


def _units(follower_cal: dict, residual: dict | None):
    from .driver import Units
    from arm import mapping as J
    theirs = {k: v for k, v in json.loads(Path(J.CALIB_PATH).read_text()).items() if not k.startswith("_")}
    return Units(follower_cal, theirs, residual)


def model_q(units, state_deg5):
    """Follower degrees (LeRobot observation.state, 5 arm joints) -> model radians, through the runner's own chain (Units.from_lerobot, with its residual)."""
    obs = {f"{m}.pos": float(v) for m, v in zip(ARM, state_deg5)}
    obs["gripper.pos"] = 0.0
    return units.from_lerobot(obs)[:5]


def fit_residual(states_deg, targets_robot_mm, follower_cal: dict, arm_raise_mm: float, fit=("shoulder_lift", "elbow_flex", "wrist_flex"), arm=None, prior_deg=100.0):
    """Least-squares joint offsets (deg, the units of calib/joint_residual_deg.json) such that FK(model_q(state; residual)) = target for every held pose.
    `fit` = joints that get an offset (shoulder_pan is absorbed by the board's yaw; the wrist roll does not move the tip). A very weak prior (1 mm of residual per prior_deg degrees) only breaks ties."""
    from scipy.optimize import least_squares
    arm = arm or _kin()
    S = np.asarray(states_deg, float)[:, :5]
    T = np.asarray(targets_robot_mm, float)
    idx = [ARM.index(j) for j in fit]

    def tips(x, res_units=None):
        res = {ARM[i]: v for i, v in zip(idx, x)}
        u = _units(follower_cal, res)
        return np.array([kin_to_robot(arm.fk(model_q(u, s)), arm_raise_mm / 1000.0) * 1000.0 for s in S])

    def resid(x):
        return np.concatenate([(tips(x) - T).ravel(), np.asarray(x) / prior_deg])

    x0 = np.zeros(len(idx))
    sol = least_squares(resid, x0, diff_step=1e-4, xtol=1e-12, ftol=1e-12, gtol=1e-12)
    before = np.linalg.norm(tips(x0) - T, axis=1)
    after = np.linalg.norm(tips(sol.x) - T, axis=1)
    # leave-one-out: the fit without pose i predicts pose i to loo[i] mm
    loo = []
    for i in range(len(S)):
        keep = [k for k in range(len(S)) if k != i]
        Sk, Tk = S[keep], T[keep]

        def r2(x):
            res = {ARM[j]: v for j, v in zip(idx, x)}
            u = _units(follower_cal, res)
            t = np.array([kin_to_robot(arm.fk(model_q(u, s)), arm_raise_mm / 1000.0) * 1000.0 for s in Sk])
            return np.concatenate([(t - Tk).ravel(), np.asarray(x) / prior_deg])
        xs = least_squares(r2, x0, diff_step=1e-4, xtol=1e-12, ftol=1e-12, gtol=1e-12).x
        u = _units(follower_cal, {ARM[j]: v for j, v in zip(idx, xs)})
        loo.append(float(np.linalg.norm(kin_to_robot(arm.fk(model_q(u, S[i])), arm_raise_mm / 1000.0) * 1000.0 - T[i])))
    return dict(joint_residual_deg={ARM[i]: round(float(v), 3) for i, v in zip(idx, sol.x)}, rms_before_mm=float(np.sqrt((before ** 2).mean())), rms_after_mm=float(np.sqrt((after ** 2).mean())),
                max_after_mm=float(after.max()), loo_mm=[round(v, 2) for v in loo], n=len(S))


def targets_from_spec(spec: dict, stills: dict, board_model: dict):
    """spec: {"<episode>:<still>": {"square": "e4", "height_mm": 20}} (height of the tool tip above the board surface; 0 = touching) -> (states_deg (N,5), targets (N,3) mm robot frame)."""
    from board_geometry import load_board_model
    bm = load_board_model(board_model)
    S, T = [], []
    for row in stills["stills"]:
        key = f"{row['episode']}:{row['still']}"
        if key not in spec:
            continue
        c = np.array(bm.square_center(spec[key]["square"]), float)
        c[2] = bm.top_surface_z_mm + float(spec[key].get("height_mm", 0.0))
        S.append(row["state_deg"][:5])
        T.append(c)
    if len(S) < 4:
        raise SystemExit(f"need at least 4 held poses with targets, got {len(S)}: three joints are fitted, three of the equations are the tip's x y z")
    return np.array(S), np.array(T)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("board")
    b.add_argument("board_base"); b.add_argument("--arm-raise-mm", type=float, required=True, help="height of the arm's base plane above the table (the runner's frame has z = 0 on the table)")
    b.add_argument("--out", required=True)
    r = sub.add_parser("residual")
    r.add_argument("stills_json"); r.add_argument("--targets", required=True); r.add_argument("--board-model", required=True)
    r.add_argument("--follower-calib", required=True); r.add_argument("--arm-raise-mm", type=float, required=True); r.add_argument("--out", required=True)
    r.add_argument("--fit", default="shoulder_lift,elbow_flex,wrist_flex")
    a = ap.parse_args(argv)
    if a.cmd == "board":
        m = board_model_from_touch(json.loads(Path(a.board_base).read_text()), a.arm_raise_mm)
        Path(a.out).write_text(json.dumps(m, indent=1))
        print(f"board model: square {m['square_mm']:.2f} mm, centre {np.round(m['center_mm'], 1).tolist()} mm, yaw {m['yaw_deg']:.1f} deg -> {a.out}")
        return
    st = json.loads(Path(a.stills_json).read_text())
    S, T = targets_from_spec(json.loads(Path(a.targets).read_text()), st, json.loads(Path(a.board_model).read_text()))
    cal = {k: v for k, v in json.loads(Path(a.follower_calib).read_text()).items() if not k.startswith("_")}
    f = fit_residual(S, T, cal, a.arm_raise_mm, tuple(a.fit.split(",")))
    out = dict(f["joint_residual_deg"], _comment=f"long follower ONLY; fitted from {a.stills_json} (n={f['n']}), rms {f['rms_before_mm']:.1f} -> {f['rms_after_mm']:.1f} mm, leave-one-out {f['loo_mm']}")
    Path(a.out).write_text(json.dumps(out, indent=1))
    print(json.dumps(f, indent=1))
    print(f"wrote {a.out}. Check leave-one-out before use; it is only a residual if it is small and the poses spread over the board.")


if __name__ == "__main__":
    main()
