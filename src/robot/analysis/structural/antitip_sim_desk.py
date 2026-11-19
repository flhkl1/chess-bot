"""Free-base MuJoCo check of the desk-as-ground model (red-team finding 5, issue #61): the desk (legs 0.50 x 1.10 m, top 0.74 m, mass 15 kg) + clamped 720 x 800 x 18 sheet
(rigid with the desk) + board carry the robot; the human push on the follower TCP is ramped 0 -> 30 N (or the servo-limited force) at the worst work-set pose per tipping edge;
lift-off scale and slide-onset scale are compared with the quasi-static desk model (antitip_rt.desk_system).  python antitip_sim_desk.py"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                 # noqa: E402
import stability_fix as sf                   # noqa: E402
import antitip_rt as rt                      # noqa: E402
from antitip_freebase import FreeBase        # noqa: E402
from antitip_data import EXT                 # noqa: E402

OUT = rt.OUT


def qs_scales(sh, F0, M0, Fv, Mv):
    rest = sh.rest(); lift = np.inf; slide = np.inf
    o0 = sh.over(0, F0[None], M0[None]); ov = sh.over(0, Fv[None], Mv[None])
    for e in rest:
        b = float(ov[e][0])
        if b > 1e-9:
            lift = min(lift, (rest[e] - float(o0[e][0])) / b)
    for lam in np.linspace(0, 1.5, 3001):
        F = F0 + lam * Fv; Fh = np.hypot(F[0], F[1]); N = sh.Wtot - F[2]
        if Fh >= sh.mu * N:
            slide = lam; break
    return float(lift), float(slide)


def sim_case(q, Fv, mu, m_desk, pay=0.06):
    X, Y = 0.50, 1.10; xf = -0.72 / 2 + 0.075
    mass = m_desk + rt.dsg.sf.PLY18 * 0.72 * 0.8
    fb = FreeBase(EXT, pay, X=X, Y=Y, t=0.758, mass=mass, pan_from_front=X / 2 - xf, pan_y=-0.10, holds=[], mu=mu, extra_mass=sf.BOARD_MASS, extra_xy=(0.0, 0.0), dt=0.0005)
    fb.reset(q); dt = fb.m.opt.timestep; ns, nr = int(2.0 / dt), int(6.0 / dt)
    lg = fb.run(ns + nr + int(0.3 / dt), lambda k: (q, np.zeros(4)), lambda k: Fv * (0.0 if k < ns else min(1.0, (k - ns) / nr)), log_every=20)
    t = np.array(lg["t"]); lam = np.clip((t - 2.0) / 6.0, 0, 1)
    lift = np.array(lg["lift"]) > 0.3; slide = np.hypot(*(np.array(lg["disp"]).T)) > 0.005
    f = lambda m: float(lam[np.argmax(m & (lam > 0))]) if (m & (lam > 0)).any() else None
    return f(lift), f(slide)


def main():
    fol, led, robot, Z = rt.sets(); fol_a = sw.Arm(0.06, ext=EXT); out = []
    W, SFt = fol["human 30 N push/pull [work set]"]
    for mu, md in ((0.3, 15.0), (0.15, 15.0), (0.5, 15.0)):
        sh = rt.desk_system(robot, False, 0.72, rt.dsg.sf.PLY18 * 0.72 * 0.8, mu, md)
        o = sh.over(0, W["F"], W["M"])
        for e in ("front", "rear", "left", "right"):
            i = int(np.argmax(o[e])); info = W["info"][i]; q = info[:4]; u = info[4:7]; s = info[7]
            F0, M0, _, p = fol_a.eval(q); Fv = s * u; Mv = np.cross(p - fol_a.O, Fv)
            ql, qsl = qs_scales(sh, F0, M0, Fv, Mv)
            sl, ssl = sim_case(q, Fv, mu, md)
            row = dict(mu=mu, desk_kg=md, edge=e, q_deg=np.degrees(q).round(0).tolist(), F_N=float(s), qs_lift_lambda=ql, sim_lift_lambda=sl, qs_slide_lambda=qsl, sim_slide_lambda=ssl)
            print(row, flush=True); out.append(row)
    json.dump(out, open(OUT / "freebase_desk.json", "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
