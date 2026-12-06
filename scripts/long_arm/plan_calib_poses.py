#!/usr/bin/env python3
"""Pose plan for the long arm's kinematic fit (calib agent, 2026-12-04): extra wrist-camera looks and look-then-touch pairs that pin the terms
the sweep runs/20261203_231154 leaves weak (camera-mount translation vs board offset), plus a predicted-conditioning table.

  python scripts/long_arm/plan_calib_poses.py runs/20261203_231154 --out scripts/long_arm/calib_pose_plan.json

Every pose is solved on the same flat twin the fit uses (joints in the planner frame, radians, like wrist_board_looks.json's q) and kept inside
the real limits: shoulder_lift >= -7 deg, wrist_roll within +-95 deg, elbow <= 78.2 deg, the twin's own joint ranges, the camera >= 40 mm and the
jaw tip >= 15 mm above the board plane, and >= MIN_CORNERS lattice corners in view. NOT checked: mesh self-collision, and the table groups beside
the board (their positions are not in this repo): run the poses through the runner's own floor guard.
Conditioning: posterior sd (Gauss-Newton, 2 px per corner, the fit's priors, a touch = 4 mm) of the weak parameters for the existing data and
after each addition; the added looks are synthetic (corners projected through the current model), so only their geometry counts.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fit_kinematics as FK  # noqa: E402
import validate_fit as VF  # noqa: E402
from fit_kinematics import NAMES, SIG  # noqa: E402

LIFT_MIN, ROLL_MAX, ELBOW_MAX = np.radians(-7.0), np.radians(95.0), np.radians(78.2)
MIN_CORNERS, IMG_W, IMG_H = 8, 1280, 720
CAM_MIN_M, TIP_MIN_M = 0.040, 0.015
WEAK = ("t_x", "t_y", "t_z", "b_dx", "b_dy", "b_dz", "dq_roll", "w_z", "dtool", "dq_lift", "dq_elbow", "dq_wflex")


def _touch_point(bm, label):                                   # also accepts 'p:f,r' = lattice point (f, r) in squares
    if label.startswith("p:"):
        f, r = (float(v) for v in label[2:].split(","))
        return f, r
    return _orig_touch_point(bm, label)


_orig_touch_point = FK.touch_point
FK.touch_point = _touch_point


class Planner:
    def __init__(self, cfg_path, runs):
        self.cfg, self.bm, self.wb, self.C = VF.setup(cfg_path)
        self.wb.bm = self.bm
        tw = self.wb.tw
        self.lo, self.hi = np.array(tw.jlo[:5], float), np.array(tw.jhi[:5], float)
        self.lo[1] = max(self.lo[1], LIFT_MIN)
        self.lo[4], self.hi[4] = max(self.lo[4], -ROLL_MAX), min(self.hi[4], ROLL_MAX)
        self.hi[2] = min(self.hi[2], ELBOW_MAX)
        self.looks = FK.load_looks(runs)
        n = np.asarray(self.wb.n, float)
        self.n = n if n[2] > 0 else -n
        self.mask = FK.__dict__.get("gripper_mask") or None
        from real.wrist_board import gripper_mask
        self.mask = gripper_mask(IMG_H, IMG_W)

    def P(self, f, r):
        return FK.board_point(self.bm, f, r)

    def plane_h(self, x):
        return float(self.n @ (x - self.P(4, 4)))

    def seeds(self, P, rho):
        near = sorted(self.looks, key=lambda lk: np.linalg.norm(FK.board_point(self.bm, *lk["corners"][0][:2]) - P))[:3]
        out = []
        for lk in near:
            for dp in (0.0, 0.15, -0.15):
                q = np.array(lk["q"], float)
                q[0] += dp
                q[4] = rho
                out.append(q[:4])
        return out

    def dev(self, q):
        """angle (deg) of the gripper axis from the board normal: 0 = the natural hover attitude (the camera then looks 37 deg off the normal, fixed by its mount)."""
        _, R = self.wb.tw.kin.fk(q)
        return float(np.degrees(np.arccos(np.clip(R[:, 2] @ self.n, -1, 1))))

    def look_q(self, f, r, cam_h, dev_deg, rho_deg):
        P, rho = self.P(f, r), np.radians(rho_deg)

        def res(x):
            q = np.r_[x, rho]
            T = self.wb.cam_pose(q)
            c, a = T[:3, 3], T[:3, 2]
            h = self.n @ (c - self.P(4, 4)) if False else self.n @ (c - P)
            s = -h / (self.n @ a)
            hit = c + a * s
            return np.r_[(hit - P) * 1000.0, (h - cam_h) * 1000.0, self.dev(q) - dev_deg]
        best = None
        for s0 in self.seeds(P, rho):
            sol = least_squares(res, np.clip(s0, self.lo[:4], self.hi[:4]), bounds=(self.lo[:4], self.hi[:4]))
            if best is None or sol.cost < best.cost:
                best = sol
        q = np.r_[best.x, rho]
        return q, float(np.sqrt(2 * best.cost / 5))

    def touch_q(self, f, r, rho_deg=0.0, dtool=0.0046, lift_m=0.0):
        P, rho = self.P(f, r) + self.n * lift_m, np.radians(rho_deg)

        def res(x):
            q = np.r_[x, rho]
            pos, R = self.wb.tw.kin.fk(q)
            tip = np.asarray(pos, float) + R[:, 2] * dtool
            return np.r_[(tip - P) * 1000.0, self.dev(q)]
        best = None
        for s0 in self.seeds(P, rho):
            sol = least_squares(res, np.clip(s0, self.lo[:4], self.hi[:4]), bounds=(self.lo[:4], self.hi[:4]))
            if best is None or sol.cost < best.cost:
                best = sol
        q = np.r_[best.x, rho]
        return q, float(np.linalg.norm(res(best.x)[:3]))

    def visible(self, q):
        T = self.wb.cam_pose(q)
        pts = [(f, r) for f in range(9) for r in range(9)]
        uv, z = FK.RF.project_points(T, self.wb.K, np.array([self.P(f, r) for f, r in pts]))
        out = []
        for (f, r), (u, v), zz in zip(pts, uv, z):
            if zz > 0 and 30 <= u < IMG_W - 30 and 30 <= v < IMG_H - 30 and self.mask[int(v), int(u)]:
                out.append([f, r, float(u), float(v)])
        return out

    def clearances(self, q):
        T = self.wb.cam_pose(q)
        pos, R = self.wb.tw.kin.fk(q)
        tip = np.asarray(pos, float) + R[:, 2] * 0.0046
        return float(self.n @ (T[:3, 3] - self.P(4, 4))), float(self.n @ (tip - self.P(4, 4)))

    def entry(self, kind, ident, f, r, cam_h, dev, rho, **extra):
        q, err = self.look_q(f, r, cam_h, dev, rho)
        corners = self.visible(q)
        cam_c, tip_c = self.clearances(q)
        T = self.wb.cam_pose(q)
        ok = (err < 1.5 and len(corners) >= MIN_CORNERS and cam_c * 1000 >= CAM_MIN_M * 1000 and tip_c * 1000 >= TIP_MIN_M * 1000
              and np.all(q[:5] >= self.lo - 1e-6) and np.all(q[:5] <= self.hi + 1e-6))
        d = dict(id=ident, kind=kind, lattice_point=[f, r], cam_height_mm=round(cam_h * 1000), gripper_dev_deg_target=dev, roll_deg=rho,
                 q_rad=[round(float(v), 5) for v in q], q_deg=[round(float(np.degrees(v)), 2) for v in q], solve_err_mm=round(err, 2),
                 n_corners_in_view=len(corners), cam_clear_mm=round(cam_c * 1000, 1), tip_clear_mm=round(tip_c * 1000, 1),
                 optical_axis_tilt_deg=round(float(np.degrees(np.arccos(abs(self.n @ T[:3, 2])))), 1), gripper_dev_deg=round(self.dev(q), 1), feasible=bool(ok), **extra)
        return d, corners, bool(ok)


def sd_table(P, looks, touches, touch_mm=4.0):
    """posterior sd (deg / mm) of the weak parameters: Gauss-Newton at p = 0, 2 px per corner, the fit's priors."""
    FK.TOUCH_MM = touch_mm
    sel = set(range(len(looks)))
    J = VF.jac(np.zeros(len(NAMES)), looks, P.wb, P.bm, P.C, sel, touches)
    H = J.T @ J / 2.0 ** 2 + np.diag(1 / SIG ** 2)
    cov = np.linalg.inv(H)
    unit = lambda n, v: float(np.degrees(v) if n.startswith(("dq", "w_", "b_yaw", "b_t")) and n != "dtool" else v * 1000)
    out = {n: round(unit(n, np.sqrt(cov[i, i])), 2) for i, n in enumerate(NAMES) if n in WEAK}
    sv = np.linalg.svd(J * SIG, compute_uv=False)
    out["min_singular_px_per_prior_sd"] = round(float(sv[-2] if sv[-1] < 1e-6 else sv[-1]), 2)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--config", default=str(FK.ROOT / "calib" / "ik_real_long.json"))
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "calib_pose_plan.json"))
    a = ap.parse_args(argv)
    P = Planner(a.config, a.runs)
    ref = [round(float(np.median([P.clearances(np.array(lk["q"], float))[0] for lk in P.looks if abs(lk["height_m"] - h) < 1e-6])) * 1000)
           for h in (0.075, 0.11)]
    print("camera height above the board for the existing 75 / 110 mm hovers (mm):", ref)

    A, B, C = [], [], []
    A_sq = {"c2": (2.5, 1.5), "g2": (6.5, 1.5), "d4": (3.5, 3.5), "h5": (7.5, 4.5), "c6": (2.5, 5.5), "g6": (6.5, 5.5)}
    heights = [0.060, 0.187]                                      # camera height above the board: one below the sweep's 107 / 142 mm, one above
    for sq, (f, r) in A_sq.items():
        for h in heights:
            A.append(P.entry("height", f"H_{sq}_{round(h * 1000)}", f, r, h, 0.0, 0.0, square=sq))
    B_sq = {"e7_near": (4.5, 6.5), "e4_mid": (4.5, 3.5), "e2_far": (4.5, 1.5)}
    for sq, (f, r) in B_sq.items():
        for h in (ref[0] / 1000, ref[1] / 1000):
            for dev, rho in ((0.0, -60.0), (0.0, 60.0), (20.0, 0.0), (20.0, -30.0)):
                B.append(P.entry("tilt", f"T_{sq}_{round(h * 1000)}_d{int(dev)}_r{int(rho)}", f, r, h, dev, rho, square=sq))
    pairs = [(1, 1), (7, 1), (7, 7), (1, 7), (4, 4), (2, 6), (6, 2), (4, 7)]
    touches = []
    for k, (f, r) in enumerate(pairs):
        d, cor, ok = P.entry("pair_look", f"P{k}_look", float(f), float(r), ref[1] / 1000, 0.0, 0.0, pair=k)
        q, err = P.touch_q(float(f), float(r))
        cam_c, tip_c = P.clearances(q)
        tk = dict(id=f"P{k}_touch", kind="pair_touch", pair=k, lattice_point=[f, r], q_rad=[round(float(v), 5) for v in q],
                  q_deg=[round(float(np.degrees(v)), 2) for v in q], solve_err_mm=round(err, 2), tip_clear_mm=round(tip_c * 1000, 1), gripper_dev_deg=round(P.dev(q), 1),
                  feasible=bool(err < 1.5 and np.all(q >= P.lo - 1e-6) and np.all(q <= P.hi + 1e-6)))
        C.append((d, cor, tk))
    for grp in (A, B):
        print(f"{len(grp)} looks, feasible {sum(g[2] for g in grp)}")
    print("pairs feasible:", sum(c[0]["feasible"] and c[2]["feasible"] for c in C), "of", len(C))

    def syn(entries):                                              # synthetic looks (corners projected through the current model)
        return [dict(q=e["q_rad"][:5], corners=cor, square=e["id"], height_m=e.get("cam_height_mm", 0) / 1000)
                for e, cor, ok in entries if ok and cor]
    Af = [g for g in A if g[2]]
    Bf = [g for g in B if g[2]]
    pair_looks = [(c[0], c[1], c[0]["feasible"]) for c in C if c[0]["feasible"] and c[2]["feasible"]]
    pair_touch = [(f"p:{c[0]['lattice_point'][0]},{c[0]['lattice_point'][1]}", np.array(c[2]["q_rad"][:5])) for c in C if c[0]["feasible"] and c[2]["feasible"]]
    # the sweep's existing 10 touches (a1 h1 h8 a8 c:e4 c:d5 c:b2 c:g2 c:b7 c:g7), re-created at those board points (their real q is not on the branch)
    old_pts = [(0, 0), (8, 0), (8, 8), (0, 8), (4.5, 3.5), (3.5, 4.5), (1.5, 1.5), (6.5, 1.5), (1.5, 6.5), (6.5, 6.5)]
    old_touch = []
    for f, r in old_pts:
        q, err = P.touch_q(float(f), float(r))
        old_touch.append((f"p:{f},{r}", q[:5]))
    real = P.looks
    scen = {
        "S0 existing 23 looks, no touches": (real, []),
        "S1 + heights (A)": (real + syn(Af), []),
        "S2 + tilted looks (B)": (real + syn(Bf), []),
        "S3 + A + B": (real + syn(Af) + syn(Bf), []),
        "S4 existing looks + the 10 touches (4 mm)": (real, old_touch),
        "S5 S4 + A + B": (real + syn(Af) + syn(Bf), old_touch),
        "S6 S4 + 8 look-touch pairs": (real + syn(pair_looks), old_touch + pair_touch),
        "S7 S4 + A + B + 8 pairs (the full plan)": (real + syn(Af) + syn(Bf) + syn(pair_looks), old_touch + pair_touch),
    }
    table = {}
    for name, (lk, tc) in scen.items():
        table[name] = sd_table(P, lk, tc)
        print(name, table[name])
    plan = dict(
        version=1, frame="planner frame, radians, same as runs/*/wrist_board_looks.json q (pan, lift, elbow, wrist_flex, wrist_roll)",
        limits=dict(lift_min_deg=-7, roll_abs_max_deg=95, elbow_max_deg=78.2, twin_lo_deg=np.degrees(P.lo).round(1).tolist(), twin_hi_deg=np.degrees(P.hi).round(1).tolist(),
                    cam_min_mm=CAM_MIN_M * 1000, tip_min_mm=TIP_MIN_M * 1000, min_corners=MIN_CORNERS),
        notes=["looks: hold 0.8 s, record median of 3 joint reads and one RAW frame per look (as wrist-board --heights does)",
               "pair_touch poses: lower from the pair_look pose to the pair_touch pose, close/jaw end on the lattice point, record joints; no re-look in between",
               "camera heights are measured from the board plane to the camera centre; existing hovers 75/110 mm TCP = %s mm camera" % ref,
               "NOT checked: mesh self-collision; table-group squares (positions not in the repo)"],
        looks=[g[0] for g in A + B] + [c[0] for c in C], touches=[c[2] for c in C], conditioning_posterior_sd_deg_or_mm=table)
    Path(a.out).write_text(json.dumps(plan, indent=1))
    print("wrote", a.out)


if __name__ == "__main__":
    main()
