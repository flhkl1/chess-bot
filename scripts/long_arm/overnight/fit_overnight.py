#!/usr/bin/env python3
"""Overnight 2026-12-07 (#542): fit the long arm's kinematics (joint offsets), the wrist camera mount and the board pose to

  * wrist-camera looks (cal_looks.py sweeps + the turned looks of 02:24): each frame's grid corners labelled by Yuan's solver
    (src/closed_loop/perceive.py, which finds the board from the corners and checks the square colours), converted to
    fit_kinematics.py's format: corners [f, r, u, v] (f, r in squares from the a-file / rank-1 edge; u, v full-size pixels);
  * Jack's ruler holds (hold_at.py): the closed jaw held at a known FK height over a square, its offset from the square centre and its
    gap to the board read by eye: each gives the jaw tip's true position (sigma 4 mm across, 2.5 mm in height; 'touching' 4 mm).

Model and residuals are fit_kinematics.py's (scripts/long_arm/): joint offsets of shoulder_lift, elbow_flex, wrist_flex, wrist_roll; a
rotation + translation of the camera in its own frame; the board's dx, dy, dz, yaw, tilts; the jaw tip's offset along the gripper axis.
Validation: the looks of every third square are held out (whole squares, not single frames), and each hold is left out in turn.
Writes nothing live: results to OUT/fit_overnight.json and proposed calibration files to OUT/proposed/.

  cd ~/Desktop/chess/chess-bot-long-arm      # the rig's checkout (runner, calib)
  .../ik_py.sh .../fit_overnight.py --looks RUN [RUN ...] --holds holds.json --out DIR
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

RIG = Path.cwd()
sys.path.insert(0, str(RIG / "ik_chess"))
sys.path.insert(0, str(RIG / "scripts" / "long_arm"))
sys.path.insert(0, str(Path.home() / "Desktop/chess/yuan-closed-loop/src/closed_loop"))
from real import paths  # noqa: E402,F401
from real.boardlayout import default_board_model, load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402
from real.wrist_board import WristBoard, board_point  # noqa: E402
import fit_kinematics as FK  # noqa: E402
from perceive import Perception  # noqa: E402

YUAN = Path.home() / "Desktop/chess/yuan-closed-loop"
HOLD_XY_MM, HOLD_Z_MM, TOUCH_Z_MM = 4.0, 2.5, 4.0


def hinge_rot(bm, P, r_idx, th):
    """The folding board's far half (ranks 1-4: rank index < 4) turned by th (rad) about the hinge line (between ranks 4 and 5)."""
    if th == 0.0:
        return P
    H = board_point(bm, 4.0, 4.0)
    ex = board_point(bm, 5.0, 4.0) - H
    ex /= np.linalg.norm(ex)
    R = FK.rot(ex * th)
    far = np.asarray(r_idx, float) < 4.0 - 1e-9
    P = np.array(P, float)
    P[far] = H + (P[far] - H) @ R.T
    return P


def residuals_h(p, looks, wb, bm, C, prior_w=1.0, sel=None, th=0.0, kf=0.0):
    """fit_kinematics.residuals with the hinge fold."""
    dq = np.r_[0.0, p[0:4]]
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = FK.rot(p[4:7]), p[7:10]
    Rb = FK.rot([p[14], p[15], p[13]])
    out = []
    for k, lk in enumerate(looks):
        if sel is not None and k not in sel:
            continue
        T = wb.cam_pose(np.asarray(lk["q"], float) + dq) @ M
        fr = np.array(lk["corners"], float)
        P = np.array([board_point(bm, f, r) for f, r in fr[:, :2]])
        P = hinge_rot(bm, P, fr[:, 1], th)
        P = C + (P - C) @ Rb.T + p[10:13]
        K = np.array(wb.K, float)
        K[0, 0] *= 1.0 + kf
        K[1, 1] *= 1.0 + kf
        uv, z = FK.RF.project_points(T, K, P)
        out.append((uv - fr[:, 2:4]).ravel())
    r = np.concatenate(out) if out else np.zeros(0)
    return np.r_[r, prior_w * (p - FK.PRIOR_MEAN) / FK.SIG]


def label_looks(runs, wb, bm, per):
    """Every saved look -> fit_kinematics look dict, or None when the solver finds no trustworthy board pose."""
    out, why = [], {}
    C = np.asarray(bm.center_mm, float) / 1000.0
    for d in runs:
        d = Path(d)
        src = d / "looks.json" if (d / "looks.json").exists() else d / "mount_looks.json"
        for lk in json.loads(src.read_text()):
            if "q" not in lk:
                continue
            q = np.asarray(lk["q"], float)
            img = cv2.imread(str(d / lk["image"]))
            T_R_cam = wb.cam_pose(q[:5])                       # real frame (metres), current mount and joint residuals
            T_B_cam = np.linalg.inv(board_frame(bm)) @ T_R_cam
            bp = per.board_pose(img, T_B_cam)
            if not bp.get("ok") or bp.get("n", 0) < 6 or bp.get("rms_px", 9) > 3.0:
                why[f"{d.name}/{lk['image']}"] = str(bp.get("why", "few corners"))[:80]
                continue
            X, pts = np.asarray(bp["X"], float), np.asarray(bp["pts"], float) * 2.0     # half size -> full size
            corners = [[4.0 + x[0], 4.0 + x[1], u[0], u[1]] for x, u in zip(X, pts)]
            out.append(dict(square=lk["square"], height_m=float(lk.get("height_mm", 92)) / 1000.0, q=[float(v) for v in q[:5]], corners=corners,
                            heading_deg=lk.get("heading_deg"), run=d.name, image=lk["image"], T_B_cam_vision=np.asarray(bp["T"], float).tolist()))
    return out, why


def board_frame(bm):
    """T_real<-B: origin at the board centre, x toward the h-file, y toward rank 8 (Yuan's board frame), from the model's corners."""
    o = board_point(bm, 4.0, 4.0)
    ex = board_point(bm, 5.0, 4.0) - o
    ey = board_point(bm, 4.0, 5.0) - o
    ex /= np.linalg.norm(ex)
    ey -= ex * (ex @ ey)
    ey /= np.linalg.norm(ey)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = ex, ey, np.cross(ex, ey), o
    return T


def hold_residuals(p, holds, wb, bm, C, th=0.0):
    """Each hold: the jaw tip's error (board axes) against Jack's reading; a component that was not read (None) is left out."""
    return np.concatenate([np.asarray(r, float) for r in hold_components(p, holds, wb, bm, C, th=th)] or [np.zeros(0)])


def hold_components(p, holds, wb, bm, C, mm=False, th=0.0):
    dq = np.r_[0.0, p[0:4]]
    Rb = FK.rot([p[14], p[15], p[13]])
    TB = board_frame(bm)
    out = []
    for h in holds:
        pos, R = wb.tw.kin.fk(np.asarray(h["q"], float)[:5] + dq)
        tip = np.asarray(pos, float) + R[:, 2] * p[16]
        f, r = FK.touch_point(bm, "c:" + h["square"])
        P = board_point(bm, f, r) + TB[:3, 0] * (h["dx_mm"] or 0.0) / 1000 + TB[:3, 1] * (h["dy_mm"] or 0.0) / 1000 + TB[:3, 2] * (h["gap_mm"] or 0.0) / 1000
        P = hinge_rot(bm, P[None], [r], th)[0]
        P = C + Rb @ (P - C) + p[10:13]
        e = (tip - P) * 1000.0
        sz = TOUCH_Z_MM if h.get("touching") else (3.0 if (h["gap_mm"] or 0) > 30 else HOLD_Z_MM)
        comp = []
        if h["dx_mm"] is not None:
            comp += [e @ TB[:3, 0] / (1.0 if mm else HOLD_XY_MM / 2.0), e @ TB[:3, 1] / (1.0 if mm else HOLD_XY_MM / 2.0)]
        else:
            comp += [np.nan, np.nan] if mm else []
        if h["gap_mm"] is not None:
            comp += [e @ TB[:3, 2] / (1.0 if mm else sz / 2.0)]
        else:
            comp += [np.nan] if mm else []
        out.append(comp)
    return out


def hold_err(p, holds, wb, bm, C, th=0.0):
    return np.array(hold_components(p, holds, wb, bm, C, mm=True, th=th), float)          # mm (board axes: x toward h, y toward rank 8, z up); nan = not read


def pose_err(p, looks, wb, sel):
    """Camera position (mm) and angle (deg) error: the FK-predicted camera (with p) against the vision pose, in the board frame."""
    dq = np.r_[0.0, p[0:4]]
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = FK.rot(p[4:7]), p[7:10]
    TB = board_frame(wb.bm)
    Rb = FK.rot([p[14], p[15], p[13]])
    Cb = np.eye(4)
    Cb[:3, :3] = Rb
    C = np.asarray(wb.bm.center_mm, float) / 1000.0
    Cb[:3, 3] = C - Rb @ C + p[10:13]
    pe, ae = [], []
    for k in sel:
        lk = looks[k]
        T_pred = np.linalg.inv(Cb @ TB) @ wb.cam_pose(np.asarray(lk["q"], float) + dq) @ M     # the board, as corrected by p, sees the camera here
        T_v = np.asarray(lk["T_B_cam_vision"], float)
        pe.append(np.linalg.norm(T_pred[:3, 3] - T_v[:3, 3]) * 1000)
        ae.append(np.degrees(np.arccos(np.clip((np.trace(T_pred[:3, :3].T @ T_v[:3, :3]) - 1) / 2, -1, 1))))
    return np.array(pe), np.array(ae)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--looks", nargs="+", required=True)
    ap.add_argument("--holds", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--config", default=str(RIG / "calib" / "ik_real_long.json"))
    ap.add_argument("--reuse", default=None, help="looks_labelled.json of an earlier run: skip the labelling")
    ap.add_argument("--focal", action="store_true", help="also fit a scale of the wrist camera's focal length (prior sigma 3 %%)")
    ap.add_argument("--hinge", action="store_true", help="also fit the folding board's fold angle (far half about the hinge line, prior sigma 2 deg)")
    ap.add_argument("--links", action="store_true", help="also fit the upper-arm and forearm lengths (prior sigma 5 mm): the printed links were never measured")
    ap.add_argument("--flat", action="store_true", help="hold the board's two tilts at 0 (12-07: the free fit tilted it 4.5 deg, trading the tilt "
                    "against the lift offset; with --board-top-mm the flat fit is the physical one)")
    ap.add_argument("--board-top-mm", type=float, default=None, help="pin the board's top at this height in the arm frame (measured: table "
                    "under the base + board thickness). The board's height and the lift offset trade off almost exactly (12-07: the flat fit "
                    "put the top at 14 mm, the live model at 57.5; Jack measured 25 mm of board on a table at 1.8 mm)")
    a = ap.parse_args(argv)
    if a.flat:
        FK.SIG[14:16] = 1e-7                                    # b_tx, b_ty pinned at their prior mean (0) by the prior term and x_scale
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    cfg = Config.load(a.config)
    bm = load_model(cfg.board_model)
    tw = Twin(cfg, default_board_model())
    wb = WristBoard(tw, cfg, bm)
    wb.bm = bm
    import mujoco
    m = tw.w.m
    LB = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ("r0_lower_arm", "r0_wrist")]      # their offsets ARE the upper arm and the forearm
    L0 = [m.body_pos[b].copy() for b in LB]

    def set_links(d):
        for b, v0, dl in zip(LB, L0, d):
            m.body_pos[b] = v0 * (1.0 + dl / np.linalg.norm(v0))
    NL = 2 if a.links else 0
    NH = 1 if a.hinge else 0
    NF = 1 if a.focal else 0
    C = np.asarray(bm.center_mm, float) / 1000.0
    if a.board_top_mm is not None:                              # b_dz pinned so that the board's top lands at the measured height
        FK.PRIOR_MEAN[12] = a.board_top_mm / 1000.0 - C[2]
        FK.SIG[12] = 1e-7
    K = np.asarray(wb.K, float)
    per = Perception(str(RIG / "weights/board-corners-v1/board_corners_v1.pt"), str(YUAN / "weights/pose_v2_set42.pt"), K, float(bm.square_mm) / 1000.0,
                     dev="cpu", yolo_base="yolo11s-pose.yaml", colour_sign=1.0)
    per.rms_max, per.fk_gate = 3.0, 0.045
    if a.reuse:
        looks, why = json.loads(Path(a.reuse).read_text()), {}
    else:
        looks, why = label_looks(a.looks, wb, bm, per)
    holds = json.loads(Path(a.holds).read_text())
    print(f"{len(looks)} labelled looks ({sum(len(l['corners']) for l in looks)} corners), {len(why)} looks without a pose, {len(holds)} holds")
    (out / "looks_labelled.json").write_text(json.dumps(looks))
    p0 = np.zeros(len(FK.NAMES) + NL + NH + NF)
    p0[16] = FK.PRIOR_MEAN[16] = -0.0063                       # the CAD's closed-jaw tip; free with its prior sigma (15 mm)
    ps = p0.copy()                                              # the solver's start; p0 stays the live calibration (the 'before' numbers)
    ps[12] = FK.PRIOR_MEAN[12]
    XS = np.r_[FK.SIG, [0.005] * NL, [np.radians(2.0)] * NH, [0.03] * NF]
    NP = len(FK.NAMES)

    TH = [0.0]
    KF = [0.0]

    def use(p):
        set_links(p[NP:NP + NL] if NL else [0.0, 0.0])
        TH[0] = float(p[NP + NL]) if NH else 0.0
        KF[0] = float(p[NP + NL + NH]) if NF else 0.0
        return p[:NP]

    def resid(p, sel=None, hsel=None):
        q = use(p)
        r1 = residuals_h(q, looks, wb, bm, C, 1.0, sel, TH[0], KF[0])
        hs = holds if hsel is None else [holds[i] for i in hsel]
        return np.r_[hold_residuals(q, hs, wb, bm, C, TH[0]), r1, p[NP:NP + NL] / 0.005, p[NP + NL:NP + NL + NH] / np.radians(2.0), p[NP + NL + NH:] / 0.03]

    allk = list(range(len(looks)))
    fit = least_squares(lambda p: resid(p), ps, loss="soft_l1", f_scale=2.0, x_scale=XS)
    q0_, q1_ = use(p0), None
    px0 = residuals_h(q0_, looks, wb, bm, C, 0.0, None, TH[0], KF[0])[:-NP]
    pe0, ae0 = pose_err(q0_, looks, wb, allk)
    he0 = hold_err(q0_, holds, wb, bm, C, TH[0])
    q1_ = use(fit.x)
    px1 = residuals_h(q1_, looks, wb, bm, C, 0.0, None, TH[0], KF[0])[:-NP]
    pe1, ae1 = pose_err(q1_, looks, wb, allk)
    he1 = hold_err(q1_, holds, wb, bm, C, TH[0])
    # held-out squares: every third distinct square
    sqs = sorted({l["square"] for l in looks})
    held_sq = set(sqs[::3])
    held = [k for k in allk if looks[k]["square"] in held_sq]
    train = [k for k in allk if k not in held]
    fcv = least_squares(lambda p: resid(p, set(train)), ps, loss="soft_l1", f_scale=2.0, x_scale=XS)
    q_ = use(p0)
    peh0, aeh0 = pose_err(q_, looks, wb, held)
    pxh0 = residuals_h(q_, looks, wb, bm, C, 0.0, set(held), TH[0], KF[0])[:-NP]
    q_ = use(fcv.x)
    peh1, aeh1 = pose_err(q_, looks, wb, held)
    pxh1 = residuals_h(q_, looks, wb, bm, C, 0.0, set(held), TH[0], KF[0])[:-NP]
    # leave-one-out on the holds
    loo = []
    for i in range(len(holds)):
        fl = least_squares(lambda p: resid(p, None, [j for j in range(len(holds)) if j != i]), fit.x, loss="soft_l1", f_scale=2.0, x_scale=XS, max_nfev=60)
        q__ = use(fl.x)
        loo.append(float(np.sqrt(np.nansum(np.square(hold_err(q__, [holds[i]], wb, bm, C, TH[0])[0])))))
    use(fit.x)
    show = {n: (round(float(np.degrees(v)), 3) if n.startswith(("dq", "w_", "b_yaw", "b_t")) else round(float(v) * 1000, 2)) for n, v in zip(FK.NAMES, fit.x)}
    if NF:
        show["focal_scale_pct"] = round(float(fit.x[NP + NL + NH]) * 100, 3)
    if NH:
        show["hinge_fold_deg"] = round(float(np.degrees(fit.x[NP + NL])), 3)
    if NL:
        show.update(d_upper_arm=round(float(fit.x[NP]) * 1000, 2), d_forearm=round(float(fit.x[NP + 1]) * 1000, 2))
    rms = lambda v: float(np.sqrt(np.mean(np.square(v))))  # noqa: E731
    res = dict(
        looks=len(looks), corners=int(sum(len(l["corners"]) for l in looks)), squares=sqs, holds=len(holds), params=show,
        px_rms=[rms(px0), rms(px1)], camera_pos_mm_rms=[rms(pe0), rms(pe1)], camera_ang_deg_rms=[rms(ae0), rms(ae1)],
        heldout_squares=sorted(held_sq), heldout_looks=len(held), heldout_px_rms=[rms(pxh0), rms(pxh1)],
        heldout_camera_pos_mm_rms=[rms(peh0), rms(peh1)], heldout_camera_ang_deg_rms=[rms(aeh0), rms(aeh1)],
        hold_err_mm_before=[[None if not np.isfinite(x) else round(float(x), 1) for x in v] for v in he0], hold_err_mm_after=[[None if not np.isfinite(x) else round(float(x), 1) for x in v] for v in he1],
        hold_loo_mm=[round(float(v), 1) for v in loo], hold_names=[h["name"] for h in holds], no_pose=why)
    (out / "fit_overnight.json").write_text(json.dumps(res, indent=1))
    for k, v in res.items():
        if k not in ("no_pose", "hold_err_mm_before", "hold_err_mm_after"):
            print(f"{k}: {v}")
    for n, b_, a_ in zip(res["hold_names"], res["hold_err_mm_before"], res["hold_err_mm_after"]):
        print(f"  hold {n:14s} before {b_}  after {a_}")
    # proposed files (NOT live): fit_kinematics --write's logic, into OUT/proposed/
    prop = out / "proposed"
    prop.mkdir(exist_ok=True)
    d = json.loads(Path(cfg.joint_residual).read_text())
    for name, k in (("shoulder_lift", 0), ("elbow_flex", 1), ("wrist_flex", 2), ("wrist_roll", 3)):
        d[name] = round(float(d.get(name, 0.0)) + float(np.degrees(fit.x[k])), 3)
    d["_fit_overnight"] = "2026-12-07 overnight (#542): + joint offsets from the wrist-camera sweep and Jack's ruler holds; see fit_overnight.json"
    (prop / "joint_residual_long.json").write_text(json.dumps(d, indent=1) + "\n")
    he = json.loads(Path(cfg.hand_eye).read_text())
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = FK.rot(fit.x[4:7]), fit.x[7:10]
    he["T_gripper_cam"] = (np.array(he["T_gripper_cam"], float) @ M).tolist()
    he["_fit_overnight"] = "2026-12-07 overnight (#542)"
    (prop / "wrist_hand_eye_long.json").write_text(json.dumps(he, indent=1) + "\n")
    bd = json.loads(Path(cfg.board_model).read_text())
    Rb = FK.rot([fit.x[14], fit.x[15], fit.x[13]])
    move = lambda v: ((C + Rb @ (np.asarray(v, float) / 1000.0 - C) + fit.x[10:13]) * 1000.0).tolist()   # noqa: E731
    bd["corners_mm"] = {key: move(v) for key, v in bd["corners_mm"].items()}
    # 12-07: the planner (boardlayout.layout_from_board_model) reads the centre, the directions and the top, not the corners; the
    # overnight file moved only the corners and was a no-op for planning. Same rewrite as real/apply_handeye.py.
    for key in ("center_mm", "origin_mm"):
        if bd.get(key) is not None:
            bd[key] = move(bd[key])
    for key in ("normal", "files_dir", "ranks_dir"):
        bd[key] = (Rb @ np.asarray(bd[key], float)).tolist()
    bd["top_surface_z_mm"] = bd["center_mm"][2]
    bd["yaw_deg"] = float(np.degrees(np.arctan2(bd["files_dir"][1], bd["files_dir"][0])))
    bd.setdefault("notes", {})
    if isinstance(bd["notes"], dict):
        bd["notes"]["fit_overnight_20261207"] = {k: show[k] for k in ("b_dx", "b_dy", "b_dz", "b_yaw", "b_tx", "b_ty")}
    (prop / "board_model_long.json").write_text(json.dumps(bd, indent=1) + "\n")
    print("proposed files ->", prop)


if __name__ == "__main__":
    main()
