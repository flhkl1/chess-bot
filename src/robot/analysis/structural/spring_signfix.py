"""Shoulder-spring variants that keep the shoulder servo torque one-sided at every grasp/carry pose of the 8x8 board (backlash then never reverses).
Spring: rate k, free length L0 (hook to hook, slack below L0 for a plain spring; for an initial-tension spring, F = F0 + k (L-L0) above L0).
Scans L0 (shorter free length = more preload at the same hooks) and the pretension F0, reports per variant: servo torque range over the 128 poses,
smallest |tau|, number of poses with |tau| < 0.15 N.m, peak spring force over the lift working range, shoulder torque at the far corner, and
the lift angle of the extreme near-base squares (to compare with the -58 deg soft limit)."""
from __future__ import annotations

import json
import sys

import mujoco
import numpy as np

import cases as C
import kin
import loads
from common import RESULTS
from loads import SPRING, State, build_model, evaluate, spring_for, urdf_for

EXT = (140, 150)


def squares(A, s=57.0, d=70.0, tau_max=15.0):
    out = []; hk = 1.67 * s
    for i in range(8):
        for j in range(8):
            for kind, z in (("grasp", 23.5 + 0.65 * hk), ("carry", 23.5 + 1.3 * hk + 15)):
                pan = np.array([0.0, -(4 * s + d)]); p = np.array([(i - 3.5) * s, (j - 3.5) * s]); v = p - pan
                r = float(np.hypot(*v)); ang = float(np.arctan2(-v[0], v[1])); q = None
                for tau in sorted(np.arange(-tau_max, tau_max + 1e-9, 2.5), key=abs):
                    q = kin.solve(A, r, z, tau)
                    if q is not None:
                        break
                if q is not None:
                    out.append(dict(sq=(i, j), kind=kind, q=dict(shoulder_pan=ang, shoulder_lift=float(q[0]), elbow_flex=float(q[1]), wrist_flex=float(q[2]))))
    return out


def evaluate_variant(c, poses, sp, F0=0.0):
    """Servo torque with a spring of free length sp['L0'] and an extra pretension F0 (modelled as k*dL0 = F0 of extra stretch)."""
    spv = dict(sp); spv["L0"] = sp["L0"] - F0 / sp["k"]
    tl = []; fm = 0.0
    for p in poses:
        o = c.ev(State(q=p["q"], spring=True)) if False else evaluate(c.m, c.d, State(q=p["q"], spring=True), spv)
        tl.append(o["servo_torque"]["shoulder_lift"])
    for deg in range(-57, 61, 3):
        o = evaluate(c.m, c.d, State(q=dict(shoulder_lift=np.deg2rad(deg)), spring=True), spv); fm = max(fm, o["spring_force_N"])
    far = evaluate(c.m, c.d, State(q=dict(shoulder_lift=np.deg2rad(72), elbow_flex=np.deg2rad(-68), wrist_flex=np.deg2rad(25)), spring=True), spv)["servo_torque"]["shoulder_lift"]
    tl = np.array(tl)
    return dict(L0=round(spv["L0"], 1), F0=F0, tau_min=float(tl.min()), tau_max=float(tl.max()), min_abs=float(np.abs(tl).min()), n_small=int((np.abs(tl) < 0.15).sum()),
                n_pos=int((tl > 0).sum()), n_neg=int((tl < 0).sum()), peak_spring_N=fm, far_corner_tau=float(far))


if __name__ == "__main__":
    c = C.Ctx(EXT); A = kin.Arm(urdf_for(EXT)); poses = squares(A); sp = spring_for(EXT)
    res = []
    for L0 in (70.0, 60.0, 50.0, 40.0, 30.0):
        for F0 in (0.0, 2.0, 4.0):
            spx = dict(sp, L0=L0)
            res.append(evaluate_variant(c, poses, spx, F0)); r = res[-1]
            print(f"L0={L0:5.1f} F0={F0:3.1f}: tau [{r['tau_min']:+.2f},{r['tau_max']:+.2f}] min|tau|={r['min_abs']:.2f} n<0.15={r['n_small']} pos/neg={r['n_pos']}/{r['n_neg']} peak spring {r['peak_spring_N']:.1f} N far {r['far_corner_tau']:+.2f}", flush=True)
    lifts = [np.rad2deg(p['q']['shoulder_lift']) for p in poses]
    out = dict(variants=res, n_poses=len(poses), lift_min_deg=min(lifts), n_lift_below_m57=int(sum(1 for l in lifts if l < -57)))
    RESULTS.mkdir(parents=True, exist_ok=True); (RESULTS / "spring_signfix.json").write_text(json.dumps(out, indent=1)); print('lift min', min(lifts), 'n below -57', out['n_lift_below_m57'])
