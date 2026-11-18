"""TCP placement-error budget over the 64 squares: servo backlash (+-0.5 deg), encoder resolution, link compliance (from the FE/hand beams) and
the gear-lash side (sign of the net servo torque with the shoulder spring) at grasp and carry poses of the IK player.

  python tcp_budget.py --ext 125 [--square 57 --d 70]
Board geometry as in torques.py (pan axis at (0, -(4 s + d)) in board coordinates, 8x8 squares of side s)."""
from __future__ import annotations

import argparse
import json

import mujoco
import numpy as np

import cases as C
import torques as TQ
import kin
from common import RESULTS
from loads import JOINTS, State, urdf_for
import handcalc as HC
from common import ext_of

BACKLASH = np.deg2rad(0.5)          # per joint, one-sided (+-): task assumption
ENCODER = np.deg2rad(360 / 4096 / 2)   # +-half a count of the 12-bit magnetic encoder
J3 = ("shoulder_lift", "elbow_flex", "wrist_flex")


def square_pose(A, s, d, sq, z, tau_max=15.0):
    pan = np.array([0.0, -(4 * s + d)]); p = np.array([(sq[0] - 3.5) * s, (sq[1] - 3.5) * s]); v = p - pan
    r = float(np.hypot(*v)); ang = float(np.arctan2(-v[0], v[1]))
    for tau in sorted(np.arange(-tau_max, tau_max + 1e-9, 2.5), key=abs):
        q = kin.solve(A, r, z, tau)
        if q is not None:
            return r, ang, q, tau
    return r, ang, None, None


def run(ext, s=57.0, d=70.0, link_tip_mm=0.0):
    c = C.Ctx(ext); A = kin.Arm(urdf_for(ext)); hk = 1.67 * s
    z_grasp = 23.5 + 0.65 * hk; z_carry = 23.5 + 1.3 * hk + 15.0
    tabs = {l: HC.section_table(l, ext_of(l, ext), 10.0) for l in ('upper', 'fore')}
    rows = []
    for i in range(8):
        for j in range(8):
            for kind, z in (("grasp", z_grasp), ("carry", z_carry)):
                r, ang, q, tau = square_pose(A, s, d, (i, j), z)
                if q is None:
                    rows.append(dict(sq=(i, j), kind=kind, r=r, reachable=False)); continue
                qd = dict(shoulder_pan=ang, **dict(zip(J3, [float(v) for v in q])))
                o = c.ev(State(q=qd, spring=True)); c.d.qpos[:] = 0
                jp = c.jac()
                dof = [c.m.joint(n).dofadr[0] for n in JOINTS]
                Jc = np.linalg.norm(jp[:, dof], axis=0)                       # |dTCP/dq_j| (m/rad) per joint: pan, lift, elbow, wrist
                bl = float(np.sum(Jc * BACKLASH) * 1000); bl_rss = float(np.sqrt(np.sum((Jc * BACKLASH) ** 2)) * 1000)
                en = float(np.sum(Jc * ENCODER) * 1000)
                tq = o["servo_torque"]
                # link compliance (hand beams validated against the FE): tip deflection + rotation of each link times the lever to the TCP (worst-case sum)
                mj = c.m; dd = c.d; tcp = dd.site_xpos[mj.site("gripperframe").id]
                lev_u = np.linalg.norm(tcp - dd.xpos[mj.body("lower_arm").id]); lev_f = np.linalg.norm(tcp - dd.xpos[mj.body("wrist").id])
                bu = HC.beam("upper", ext_of("upper", ext), o["upper"], tab=tabs["upper"]); bf = HC.beam("fore", ext_of("fore", ext), o["fore"], tab=tabs["fore"])
                comp = abs(bu["tip_defl_mm"]) + abs(bu["tip_rot_mrad"]) * 1e-3 * lev_u * 1000 + abs(bf["tip_defl_mm"]) + abs(bf["tip_rot_mrad"]) * 1e-3 * lev_f * 1000
                rows.append(dict(sq=(i, j), kind=kind, r=r, tilt=tau, reachable=True, link_compliance_mm=comp, backlash_sum_mm=bl, backlash_rss_mm=bl_rss, encoder_mm=en,
                                 tau_lift=tq["shoulder_lift"], tau_elbow=tq["elbow_flex"], tau_wrist=tq["wrist_flex"], tau_pan=tq["shoulder_pan"],
                                 lever_mm=dict(zip(JOINTS, (1000 * Jc).round(1).tolist()))))
    ok = [r for r in rows if r.get("reachable")]
    out = dict(ext=ext, square=s, d=d, n=len(rows), n_unreachable=len(rows) - len(ok),
               backlash_sum_max_mm=max(r["backlash_sum_mm"] for r in ok), backlash_rss_max_mm=max(r["backlash_rss_mm"] for r in ok),
               encoder_max_mm=max(r["encoder_mm"] for r in ok), link_compliance_max_mm=max(r["link_compliance_mm"] for r in ok),
               tau_range={k: [min(r[k] for r in ok), max(r[k] for r in ok)] for k in ("tau_lift", "tau_elbow", "tau_wrist")},
               min_abs_tau_lift=min(abs(r["tau_lift"]) for r in ok), min_abs_tau_elbow=min(abs(r["tau_elbow"]) for r in ok),
               n_sign_flip_lift=int(sum(1 for r in ok if abs(r["tau_lift"]) < 0.15)), n_sign_flip_elbow=int(sum(1 for r in ok if abs(r["tau_elbow"]) < 0.15)))
    return out, rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--ext", default="125"); ap.add_argument("--square", type=float, default=57); ap.add_argument("--d", type=float, default=70)
    a = ap.parse_args()
    from common import parse_ext, ext_tag
    ext = parse_ext(a.ext); out, rows = run(ext, a.square, a.d)
    RESULTS.mkdir(parents=True, exist_ok=True); (RESULTS / f"tcp_budget_ext{ext_tag(ext)}.json").write_text(json.dumps(dict(summary=out, rows=rows), indent=1, default=float))
    print(json.dumps(out, indent=1))
