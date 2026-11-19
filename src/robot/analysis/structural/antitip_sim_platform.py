"""Free-base check of the FREE-STANDING heavy platform (red-team finding 6): 720 x 800 x 18 MDF (7.8 kg) + 1.5 kg board + ballast on rubber feet (mu 0.8), no clamps / screws, human push on the
follower TCP ramped to 30 N at the worst working-set pose per tipping edge; lift-off and slide-onset scales vs the quasi-static model.  python antitip_sim_platform.py"""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import stability_whole as sw, stability_fix as sf, antitip_rt as rt, antitip_sim_desk as sd
from antitip_freebase import FreeBase
from antitip_data import EXT

def platform_sheet(robot, mu, ballast):
    sh = rt.sheet_v2(robot, 0.72, False, lambda X, Y: [], mu, mass_per_m2=rt.MDF)
    sh.masses += [(sx * 0.33, sy * 0.35, 0.05, ballast / 4) for sx in (-1, 1) for sy in (-1, 1)]; sh.Wtot = sum(m[3] for m in sh.masses) * sf.G
    return sh

def sim(q, Fv, mu, ballast, pay=0.06):
    X, Y = 0.72, 0.80; xf = -X / 2 + 0.075
    fb = FreeBase(EXT, pay, X=X, Y=Y, t=0.018, mass=rt.MDF * X * Y + ballast, pan_from_front=X / 2 - xf, pan_y=-0.10, holds=[], mu=mu, extra_mass=sf.BOARD_MASS, extra_xy=(xf + 0.113 + 0.228, -0.10), dt=0.0005)
    fb.reset(q); dt = fb.m.opt.timestep; ns, nr = int(2.0 / dt), int(6.0 / dt)
    lg = fb.run(ns + nr + int(0.3 / dt), lambda k: (q, np.zeros(4)), lambda k: Fv * (0.0 if k < ns else min(1.0, (k - ns) / nr)), log_every=20)
    t = np.array(lg["t"]); lam = np.clip((t - 2.0) / 6.0, 0, 1); lift = np.array(lg["lift"]) > 0.3; slide = np.hypot(*(np.array(lg["disp"]).T)) > 0.005
    f = lambda m: float(lam[np.argmax(m & (lam > 0))]) if (m & (lam > 0)).any() else None
    return f(lift), f(slide)

fol, led, robot, Z = rt.sets(); a = sw.Arm(0.06, ext=EXT); W, SFt = fol["human 30 N push/pull [work set]"]; out = []
for mu, ballast in ((0.8, 0.0), (0.8, 6.5), (0.8, 12.5)):
    sh = platform_sheet(robot, mu, ballast); o = sh.over(0, W["F"], W["M"])
    for e in ("front", "rear", "left", "right"):
        i = int(np.argmax(o[e])); info = W["info"][i]; q = info[:4]; u = info[4:7]; s = info[7]
        F0, M0, _, p = a.eval(q); Fv = s * u; Mv = np.cross(p - a.O, Fv)
        ql, qsl = sd.qs_scales(sh, F0, M0, Fv, Mv); sl, ssl = sim(q, Fv, mu, ballast)
        row = dict(mu=mu, ballast_kg=ballast, edge=e, F_N=float(s), qs_lift_lambda=ql, sim_lift_lambda=sl, qs_slide_lambda=qsl, sim_slide_lambda=ssl); print(row, flush=True); out.append(row)
json.dump(out, open(rt.OUT / "freebase_platform.json", "w"), indent=1, default=float)
