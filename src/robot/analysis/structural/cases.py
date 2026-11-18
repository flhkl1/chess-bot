"""Load cases for the structural verification (parametric in the symmetric link extension `ext`, mm).

Every case is a MuJoCo State evaluated with loads.evaluate -> per-link interface wrenches (print frame) and servo torques.
Families: static (far-stretch / horizontal-stretch / scanned worst), dynamic (IK-player limits, torque-capped), fault (TCP blocked at servo stall,
pan stall), leader (hand force), handling (lift by the upper link; done directly in the FE driver).
"""
from __future__ import annotations

import itertools
import json

import mujoco
import numpy as np

from common import STALL_NM, RESULTS
import kin
from loads import JOINTS, State, build_model, evaluate, spring_for, urdf_for

# IK player limits (branch ik-chess, ik_chess/traj.py): pan, lift, elbow, wrist
VMAX = dict(zip(JOINTS, (3.0, 2.2, 2.6, 3.4)))
AMAX = dict(zip(JOINTS, (40.0, 30.0, 40.0, 60.0)))
J3 = ("shoulder_lift", "elbow_flex", "wrist_flex")


def far_pose(ext, z=60.0, tilt=60.0):
    A = kin.Arm(urdf_for(ext)); best = None
    for r in range(300, 800, 5):
        q = kin.solve(A, float(r), z, tilt)
        if q is not None:
            best = (r, q)
    r, q = best
    return r, dict(zip(J3, [float(v) for v in q]))


class Ctx:
    def __init__(self, ext, payload=0.06):
        self.ext = ext; self.m = build_model(ext, payload=payload); self.d = mujoco.MjData(self.m); self.spring = spring_for(ext)

    def ev(self, st):
        return evaluate(self.m, self.d, st, self.spring)

    def jac(self):
        jp = np.zeros((3, self.m.nv)); mujoco.mj_jacSite(self.m, self.d, jp, None, self.m.site("gripperframe").id); return jp


def static_scan(c: Ctx, spring: bool, payload_note="60 g king"):
    """Scan lift/elbow (wrist 0 and wrist level) for the pose maximising each link's proximal bending moment |T_prox,y| (N.mm)."""
    best = {"upper": (0, None), "fore": (0, None), "shoulder_servo": (0, None), "elbow_servo": (0, None)}
    for ql in np.deg2rad(np.arange(-90, 91, 10)):
        for qe in np.deg2rad(np.arange(-95, 96, 10)):
            for qw in np.deg2rad((-90, -45, 0, 45, 90)):
                st = State(q=dict(shoulder_lift=ql, elbow_flex=qe, wrist_flex=qw), spring=spring)
                o = c.ev(st)
                for key, val in (("upper", abs(o["upper"]["T_prox"][1])), ("fore", abs(o["fore"]["T_prox"][1])),
                                 ("shoulder_servo", abs(o["servo_torque"]["shoulder_lift"])), ("elbow_servo", abs(o["servo_torque"]["elbow_flex"]))):
                    if val > best[key][0]:
                        best[key] = (val, st)
    return best


def dynamic_state(c: Ctx, base: State, spring: bool, cap=True):
    """Worst sign combination of the IK-player accelerations (AMAX) with velocities VMAX at the pose `base`; accelerations are scaled down
    so no servo exceeds the 2.94 N.m stall when `cap` (torque-limited achievable acceleration). Returns (state, scale, required_torque_at_AMAX)."""
    best = None
    for sg in itertools.product((1, -1), repeat=4):
        qdd = {j: s * AMAX[j] for j, s in zip(JOINTS, sg)}; qd = {j: s * VMAX[j] for j, s in zip(JOINTS, sg)}
        st = State(q=base.q, qd=qd, qdd=qdd, spring=spring)
        o = c.ev(st); tau = max(abs(v) for v in o["servo_torque"].values())
        key = abs(o["upper"]["T_prox"][1]) + abs(o["fore"]["T_prox"][1])
        if best is None or key > best[0]:
            best = (key, st, o, tau)
    _, st, o, tau = best
    # torque-limited scale: servo torque is affine in the acceleration scale s (qd scaled too since velocity-squared terms are small): bisect
    scale = 1.0
    if cap and tau > STALL_NM:
        lo, hi = 0.0, 1.0
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            s2 = State(q=st.q, qd={j: v * mid ** 0.5 for j, v in st.qd.items()}, qdd={j: v * mid for j, v in st.qdd.items()}, spring=spring)
            t = max(abs(v) for v in c.ev(s2)["servo_torque"].values())
            lo, hi = (mid, hi) if t <= STALL_NM else (lo, mid)
        scale = lo
        st = State(q=st.q, qd={j: v * scale ** 0.5 for j, v in st.qd.items()}, qdd={j: v * scale for j, v in st.qdd.items()}, spring=spring)
    return st, scale, tau


def blocked_tcp(c: Ctx, q: dict, spring: bool, directions=None):
    """TCP blocked (collision / pushed onto the board): for each world direction the force that brings the most loaded servo to stall, with the
    arm statically holding. Returns list of dict(name, F, state, servo torques)."""
    out = []
    dirs = directions or {"down": (0, 0, -1), "up": (0, 0, 1), "push_in": (-1, 0, 0), "push_out": (1, 0, 0), "lateral": (0, 1, 0)}
    for name, v in dirs.items():
        v = np.array(v, float)
        def servo_max(F):
            o = c.ev(State(q=q, spring=spring, tcp_force=F * v)); return max(abs(x) for x in o["servo_torque"].values()), o
        lo, hi = 0.0, 200.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            t, _ = servo_max(mid)
            lo, hi = (mid, hi) if t <= STALL_NM else (lo, mid)
        t, o = servo_max(lo)
        out.append(dict(name=name, F=lo, servo=o["servo_torque"], o=o, state=State(q=q, spring=spring, tcp_force=lo * v)))
    return out


def leader_cases(c: Ctx, q: dict, force=20.0):
    """Operator hand force on the leader handle (modelled at the TCP) in the 6 axis directions, gravity included (no payload: use Ctx(payload~0))."""
    res = []
    for name, v in {"down": (0, 0, -1), "up": (0, 0, 1), "in": (-1, 0, 0), "out": (1, 0, 0), "side": (0, 1, 0)}.items():
        st = State(q=q, spring=True, tcp_force=force * np.array(v, float)); res.append((name, st, c.ev(st)))
    return res


def summarize(o):
    return {k: dict(T_prox=np.round(o[k]["T_prox"], 0).tolist(), F_prox=np.round(o[k]["F_prox"], 1).tolist(), F_dist=np.round(o[k]["F_dist"], 1).tolist(),
                    T_dist=np.round(o[k]["T_dist"], 0).tolist()) for k in ("upper", "fore")} | {"servo": {k: round(v, 3) for k, v in o["servo_torque"].items()}}


if __name__ == "__main__":
    import sys
    from common import parse_ext, ext_tag
    ext = parse_ext(sys.argv[1]) if len(sys.argv) > 1 else 125.0
    c = Ctx(ext); R = {}
    r, qf = far_pose(ext); R["far_pose"] = dict(r_mm=r, q_deg={k: round(float(np.rad2deg(v)), 1) for k, v in qf.items()})
    for sp in (False, True):
        tag = "spring" if sp else "nospring"
        R[f"far_{tag}"] = summarize(c.ev(State(q=qf, spring=sp)))
        b = static_scan(c, sp)
        R[f"scan_{tag}"] = {k: dict(val=round(v[0], 1), q_deg={a: round(float(np.rad2deg(x)), 0) for a, x in v[1].q.items()}) for k, v in b.items()}
        st, scale, tau = dynamic_state(c, b["shoulder_servo"][1], sp)
        R[f"dyn_{tag}"] = dict(scale=round(scale, 3), required_torque_at_AMAX=round(tau, 2), **summarize(c.ev(st)))
        R[f"blocked_{tag}"] = {x["name"]: dict(F=round(x["F"], 2), servo={k: round(v, 2) for k, v in x["servo"].items()}, T_prox_up=np.round(x["o"]["upper"]["T_prox"], 0).tolist(),
                                              T_prox_fore=np.round(x["o"]["fore"]["T_prox"], 0).tolist()) for x in blocked_tcp(c, qf, sp)}
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / f"cases_ext{ext_tag(ext)}.json").write_text(json.dumps(R, indent=1)); print(json.dumps(R, indent=1)[:6000])
