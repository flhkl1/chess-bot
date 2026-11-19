"""Red-team: K4b (4 corner M4 inserts, plate on a FIXED bench) incl. N-1, and K6 (two robots, 800x800 sheet, 4 clamps) with both robots at stall."""
import json
from pathlib import Path
import numpy as np
from rt_model import *
from rt_sheet import run_support          # re-runs rt_sheet prints; harmless

OUT = Path(__file__).resolve().parents[4] / "results" / "antitip_redteam"
print("\n######## K4b / K6")
Wd = load(); R = {}
X = 0.25
corners = [(sx * (X / 2 - .02), sy * (X / 2 - .02)) for sx in (-1, 1) for sy in (-1, 1)]
xr = X / 2 - 0.045
for lab, fail in (("all 4 inserts", ()), ("one FAR-edge insert lost (N-1)", (0,))):
    rows = run_support("K4b", X, X, 0.012, 0.45, (xr, 0.0), corners, (), fail=fail)
    R["K4b " + lab] = rows
    print("== K4b plate on a fixed bench,", lab, "(cap 600 N assumed)")
    for k, r in rows.items():
        print(f"   {k:30s} req pull per insert {r['req_pull_per_pad_N']:7.1f} N ({r['req_edge']})  {'OK' if r['req_pull_per_pad_N'] <= 600 else 'FAIL'}")
# dynamic factor on the stall cases: arm hits an obstacle at speed: reflected rotor inertia 0.028 kg m^2 at 2.2 rad/s stops in 1 deg of gear/link compliance
I, w, dth = 0.028, 2.2, np.radians(1.0)
tau_pk = 0.5 * I * w ** 2 / dth
print(f"== collision at speed: rotor KE {0.5*I*w**2:.3f} J stopped in 1 deg -> {tau_pk:.1f} N.m peak vs stall 2.94 (x{tau_pk/2.94:.1f}); the stall wrench scales roughly with it for the in-plane joints")
# K6: two robots on the 800 x 800 sheet facing each other, both at stall at the same time
Xs = 0.80; t = 0.018; sheet_kg = 600 * t * Xs * Xs
xf = -Xs / 2 + 0.052
pads = [(sx * (Xs / 2 - .02), y) for sx in (-1, 1) for y in (-.25, .25)]
ed = rect_edges(-Xs / 2, Xs / 2, -Xs / 2, Xs / 2, -t)
masses = [(0, 0, -t / 2, sheet_kg), (xf, -0.1, ZO, BASE_KG), (-xf, -0.1, ZO, BASE_KG), (xf + 0.113 + 0.228, -0.1, 0.02, 1.5)]
rest = restoring(masses, ed); lev = pad_levers(pads, ed)
def ov(Fm, O, flip):
    F, M = Fm
    if flip: F = F * np.array([-1, -1, 1]); M = M * np.array([-1, -1, 1])
    return overturn(F, M, O, {e: (P, a) for e, (P, a, n) in ed.items()})
combos = {"follower stall + follower stall (play, both blocked)": ("follower blocked TCP (stall)", "follower blocked TCP (stall)", 1.5),
          "follower stall + leader hand 30 N": ("follower blocked TCP (stall)", "leader hand 30 N", 1.5),
          "follower human 30 N + leader yank 90 N": ("follower human 30 N", "leader yank 90 N", 1.5),
          "follower stall + leader yank 90 N": ("follower blocked TCP (stall)", "leader yank 90 N", 1.5)}
print("== K6 800x800 sheet, 4 clamps (cap 500 N hand-tight): worst sample of each robot summed per edge")
for nm, (a, b, SF) in combos.items():
    o1 = ov(Wd[a], (xf, -0.1, ZO), False); o2 = ov(Wd[b], (-xf, -0.1, ZO), True)
    over = {e: o1[e] + o2[e] for e in ed}
    for fl in ((), (2,)):
        req = required_pull(over, rest, lev, SF, fl); e = max(req, key=req.get)
        R[f"K6 {nm} fail{fl}"] = req[e]
        print(f"   {nm:55s} {'one rear clamp lost' if fl else 'all 4 clamps     '}: req {req[e]:7.1f} N ({e})  {'OK' if req[e] <= 500 else 'FAIL'}")
json.dump(R, open(OUT / "rt_k4k6.json", "w"), indent=1, default=float)
