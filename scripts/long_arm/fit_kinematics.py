#!/usr/bin/env python3
"""Fit the long arm's kinematics to wrist-camera lattice sweeps (2026-12-03): joint offsets, a small correction of the camera mount (hand-eye)
and the board pose, by least squares on the reprojection of every lattice corner the wrist camera found.

Why: the long arm's joint residuals came from 10 teleop touches on the board, and the wrist camera's estimate of a piece moved 5-9 mm between
poses a few mm apart (DEC3, evening): table grasps missed. A sweep (`run.py wrist-board --squares ... --heights 0.075,0.11 --execute`) keeps,
per look, the measured joints and the sub-pixel lattice corners with their (file, rank) index; the same chain the runner uses (twin FK, mapped
out of the tilted scene, x the mount, newK) predicts each corner; the fit moves:
  dq   joint offsets (deg) of shoulder_lift, elbow_flex, wrist_flex, wrist_roll (pan stays: its offset is the board's yaw)
  w, t a rotation (deg) and translation (mm) of the camera in its own frame (mount := mount @ [R(w) | t])
  board  dx, dy, dz (mm), yaw, tilt_x, tilt_y (deg) of the lattice about the board centre
with weak priors (all start at 0) and a robust loss. Cross-validation: every third look held out.

  scripts/long_arm/ik_py.sh scripts/long_arm/fit_kinematics.py runs/<sweep> [more sweeps] [--write]
--write: joint offsets added to calib/joint_residual_long.json, the mount to calib/wrist_hand_eye_long.json (config hand_eye points there),
the board correction into calib/board_model_long.json; backups (.bak) of each.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
from real import paths  # noqa: E402,F401
from real import refine as RF  # noqa: E402
from real.boardlayout import default_board_model, load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402
from real.wrist_board import WristBoard, board_point  # noqa: E402

NAMES = ("dq_lift", "dq_elbow", "dq_wflex", "dq_roll", "w_x", "w_y", "w_z", "t_x", "t_y", "t_z",
         "b_dx", "b_dy", "b_dz", "b_yaw", "b_tx", "b_ty", "dtool")
SIG = np.r_[[np.radians(2.0)] * 4, [np.radians(2.0)] * 3, [0.004] * 3, [0.004] * 3, [np.radians(1.0)] * 3, [0.015]]   # prior sigmas
PRIOR_MEAN = np.zeros(len(NAMES))
TOUCH_MM = 4.0          # a teleop touch's own error (hand-held leader, jaw end on the board): ~4 mm
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


def touch_point(bm, label):
    """'a1' / 'h8' (playing-area corners of the corner squares) or 'c:e4' (a square centre) -> (f, r) in squares for wrist_board.board_point."""
    if label.startswith("c:"):
        return ord(label[2]) - ord("a") + 0.5, int(label[3]) - 1 + 0.5
    return {"a1": (0, 0), "h1": (8, 0), "h8": (8, 8), "a8": (0, 8)}[label]


def load_touches(cfg, stills_json, specs):
    """The teleop touches (scripts/long_arm/fit_board_touches.py's data): joints in the model frame through TODAY's units (residuals included)."""
    from real.driver import Units
    st = {(r["episode"], r["still"]): r for r in json.loads(Path(stills_json).read_text())["stills"]}
    units = Units.from_config(cfg)
    names = [f"{m}.pos" for m in JOINTS + ["gripper"]]
    out = []
    for spec in specs:
        lab, key = spec.split("=")
        ep, sti = (int(v) for v in key.split(":"))
        out.append((lab, units.from_lerobot(dict(zip(names, st[(ep, sti)]["state_deg"])))[:5]))
    return out


def rot(v):
    import cv2
    return cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]


def load_looks(dirs):
    looks = []
    for d in dirs:
        for lk in json.loads((Path(d) / "wrist_board_looks.json").read_text()):
            if len(lk["corners"]) >= 3:
                lk["run"] = str(d)
                looks.append(lk)
    return looks


def residuals(p, looks, wb, bm, C, prior_w=1.0, sel=None, touches=()):
    dq = np.r_[0.0, p[0:4]]
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rot(p[4:7]), p[7:10]
    Rb = rot([p[14], p[15], p[13]])
    out = []
    for lab, q in touches:                                     # the jaw end on the board: FK + dtool along the gripper axis == the board point
        pos, R = wb.tw.kin.fk(np.asarray(q, float) + dq)
        tip = np.asarray(pos, float) + R[:, 2] * p[16]
        f, r = touch_point(bm, lab)
        P = C + Rb @ (board_point(bm, f, r) - C) + p[10:13]
        out.append((tip - P) * 1000.0 / TOUCH_MM * 2.0)       # in 'pixels': 1 touch-sigma = 2 px (one corner's)
    for k, lk in enumerate(looks):
        if sel is not None and k not in sel:
            continue
        T = wb.cam_pose(np.asarray(lk["q"], float) + dq) @ M
        fr = np.array(lk["corners"], float)
        P = np.array([board_point(bm, f, r) for f, r in fr[:, :2]])
        P = C + (P - C) @ Rb.T + p[10:13]
        uv, z = RF.project_points(T, wb.K, P)
        out.append((uv - fr[:, 2:4]).ravel())
    r = np.concatenate(out) if out else np.zeros(0)
    return np.r_[r, prior_w * (p - PRIOR_MEAN) / SIG]


def per_look_rms(p, looks, wb, bm, C):
    res = []
    for k in range(len(looks)):
        r = residuals(p, looks, wb, bm, C, 0.0, sel={k})[:-len(p)]
        res.append(float(np.sqrt(np.mean(r ** 2))))
    return res


def touch_err_mm(p, touches, wb, bm, C):
    dq = np.r_[0.0, p[0:4]]
    Rb = rot([p[14], p[15], p[13]])
    e = []
    for lab, q in touches:
        pos, R = wb.tw.kin.fk(np.asarray(q, float) + dq)
        tip = np.asarray(pos, float) + R[:, 2] * p[16]
        f, r = touch_point(bm, lab)
        e.append(float(np.linalg.norm(tip - (C + Rb @ (board_point(bm, f, r) - C) + p[10:13])) * 1000.0))
    return e


def main(argv=None):
    from scipy.optimize import least_squares
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--config", default=str(ROOT / "calib" / "ik_real_long.json"))
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--dtool-mm", type=float, default=None,
                    help="pin the touching jaw end at this offset along the gripper axis (mm, + = toward the wrist; the CAD's closed-jaw tip: -6.3). "
                         "Free (prior 0 +- 15 mm) it trades against the mount and the joint offsets: the 2026-12-03 fit put the jaw end 4.6 mm ABOVE "
                         "the TCP and the planner's fingers ~11 mm below the real ones (touch-off probe, 2026-12-04)")
    ap.add_argument("--touches", default=str(ROOT / "runs" / "long_touch_1934" / "stills.json"))
    ap.add_argument("--touch", nargs="*", default="a1=0:13 h1=0:15 h8=0:17 a8=0:20 c:e4=1:6 c:d5=1:7 c:b2=1:8 c:g2=1:12 c:b7=1:13 c:g7=1:18".split(),
                    help="LABEL=EP:STILL (the touches of calib/board_model_long.json's notes); none = camera only")
    a = ap.parse_args(argv)
    cfg = Config.load(a.config)
    bm = load_model(cfg.board_model)
    tw = Twin(cfg, default_board_model())                     # a FLAT twin: its kinematics are the real frame (the tilted board's twin works in a rotated scene)
    wb = WristBoard(tw, cfg, bm)
    touches = load_touches(cfg, a.touches, a.touch) if a.touch else []
    print(f"{len(touches)} touches")
    C = np.asarray(bm.center_mm, float) / 1000.0
    looks = load_looks(a.runs)
    n_c = sum(len(lk["corners"]) for lk in looks)
    print(f"{len(looks)} looks, {n_c} corners")
    p0 = np.zeros(len(NAMES))
    if a.dtool_mm is not None:
        PRIOR_MEAN[16] = p0[16] = a.dtool_mm / 1000.0
        SIG[16] = 1e-5
    r0 = residuals(p0, looks, wb, bm, C, 0.0)[:-len(p0)]
    print(f"before: {np.sqrt(np.mean(r0 ** 2)):.2f} px rms")
    print("touches before (mm):", [round(v, 1) for v in touch_err_mm(p0, touches, wb, bm, C)])
    fit = least_squares(residuals, p0, args=(looks, wb, bm, C, 1.0, None, touches), loss="soft_l1", f_scale=2.0, x_scale=SIG)
    print("touches after (mm): ", [round(v, 1) for v in touch_err_mm(fit.x, touches, wb, bm, C)])
    r1 = residuals(fit.x, looks, wb, bm, C, 0.0)[:-len(p0)]
    print(f"after:  {np.sqrt(np.mean(r1 ** 2)):.2f} px rms")
    show = {n: (round(float(np.degrees(v)), 3) if n.startswith(("dq", "w_", "b_yaw", "b_t")) and n != "dtool" else round(float(v) * 1000, 2)) for n, v in zip(NAMES, fit.x)}
    print("parameters (deg / mm):", show)
    # cross-validation: fit on 2/3 of the looks, score the held-out third
    held = set(range(0, len(looks), 3))
    train = [k for k in range(len(looks)) if k not in held]
    fcv = least_squares(lambda p: residuals(p, looks, wb, bm, C, sel=set(train), touches=touches), p0, loss="soft_l1", f_scale=2.0, x_scale=SIG)
    rh0 = residuals(p0, looks, wb, bm, C, 0.0, sel=held)[:-len(p0)]
    rh1 = residuals(fcv.x, looks, wb, bm, C, 0.0, sel=held)[:-len(p0)]
    print(f"held-out looks ({len(held)}): {np.sqrt(np.mean(rh0 ** 2)):.2f} px -> {np.sqrt(np.mean(rh1 ** 2)):.2f} px rms")
    b = per_look_rms(p0, looks, wb, bm, C)
    f_ = per_look_rms(fit.x, looks, wb, bm, C)
    for lk, x, y in zip(looks, b, f_):
        print(f"  {lk['square']:3s} {lk['height_m'] * 1000:4.0f} mm  {len(lk['corners']):3d} corners  {x:6.1f} -> {y:5.1f} px")
    out = Path(a.runs[0]) / "fit_kinematics.json"
    out.write_text(json.dumps(dict(params=show, rms_px_before=float(np.sqrt(np.mean(r0 ** 2))), rms_px_after=float(np.sqrt(np.mean(r1 ** 2))),
                                   heldout_px=[float(np.sqrt(np.mean(rh0 ** 2))), float(np.sqrt(np.mean(rh1 ** 2)))], looks=len(looks), corners=n_c), indent=1))
    print("wrote", out)
    if a.write:
        res_p = Path(cfg.joint_residual)
        d = json.loads(res_p.read_text())
        res_p.with_suffix(".json.bak").write_text(json.dumps(d, indent=1) + "\n")
        for name, k in (("shoulder_lift", 0), ("elbow_flex", 1), ("wrist_flex", 2), ("wrist_roll", 3)):
            d[name] = round(float(d.get(name, 0.0)) + float(np.degrees(fit.x[k])), 3)
        d["_fit_kinematics"] = f"{out}: + joint offsets from the wrist-camera lattice sweep"
        res_p.write_text(json.dumps(d, indent=1) + "\n")
        he = json.loads(Path(cfg.hand_eye).read_text())
        T = np.array(he["T_gripper_cam"], float)
        M = np.eye(4)
        M[:3, :3], M[:3, 3] = rot(fit.x[4:7]), fit.x[7:10]
        he["T_gripper_cam"] = (T @ M).tolist()
        he["_fit_kinematics"] = str(out)
        new_he = ROOT / "calib" / "wrist_hand_eye_long.json"
        new_he.write_text(json.dumps(he, indent=1) + "\n")
        bmp = Path(cfg.board_model)
        bd = json.loads(bmp.read_text())
        bmp.with_suffix(".json.bak2").write_text(json.dumps(bd, indent=1) + "\n")
        Rb = rot([fit.x[14], fit.x[15], fit.x[13]])
        for key, v in bd["corners_mm"].items():
            P = np.asarray(v, float) / 1000.0
            bd["corners_mm"][key] = ((C + Rb @ (P - C) + fit.x[10:13]) * 1000.0).tolist()
        bmp.write_text(json.dumps(bd, indent=1) + "\n")
        cf = Path(a.config)
        cd = json.loads(cf.read_text())
        cd["hand_eye"] = str(new_he.relative_to(ROOT))
        cf.write_text(json.dumps(cd, indent=1) + "\n")
        print("wrote", res_p, new_he, bmp, "and pointed the config at the new hand-eye (backups .bak)")


if __name__ == "__main__":
    main()
