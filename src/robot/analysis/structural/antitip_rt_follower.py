"""Follower-only tiers (leader stays STOCK, user decision): operating; + human 10 N touch (SF 2); + human 30 N push (fault, SF 1.5), for (a) the clamped sheet on a desk (desk-as-ground ballast)
and (b) the free-standing heavy platform on rubber feet.  python antitip_rt_follower.py"""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import stability_whole as sw, stability_fix as sf, antitip_rt as rt
from antitip_data import EXT

fol, led, robot, Z = rt.sets()
a = sw.Arm(0.06, ext=EXT); Qs = sw.filter_poses(a, sw.pose_grid((9, 9, 9, 7))); sw.RMIN = 0.06
Qw = np.array([q for q in Qs if (a.eval(q) and a.d.site_xpos[a.sid][2] <= rt.WORK_Z)])
H10 = sw.stall_data(a, Qw, sw.sphere(162), cap=10.0, drop_capped=False)
T1 = [("static", 2.0, [(0, fol["static"][0])]), ("e7-e5", 2.0, [(0, fol["operating e7-e5"][0])]), ("AlphaZero", 2.0, [(0, fol["operating AlphaZero"][0])])]
T2 = [("human 10 N", 2.0, [(0, dict(F=H10["F"], M=H10["M"], info=H10["info"]))])]
T3 = [("human 30 N", 1.5, [(0, fol["human 30 N push/pull [work set]"][0])])]
TIERS = {"operating (static, e7-e5, AlphaZero)": T1, "+ human 10 N touch (SF 2)": T1 + T2, "+ human 30 N push, fault (SF 1.5)": T1 + T2 + T3}
R = {"desk": {}, "platform": {}}
print("desk-as-ground: ballast (kg) on the clamped / resting platform, desk 15 / 20 / 30 kg")
for tn, cb in TIERS.items():
    for mu in (0.15, 0.3, 0.5):
        row = []
        for md in (15.0, 20.0, 30.0):
            b = rt.min_ballast(robot, cb, 0.72, rt.MDF * 0.72 * 0.8, mu, md, False); row.append(None if b is None else round(b, 1))
        R["desk"][f"{tn} | floor mu {mu}"] = row; print(f"  {tn:40s} floor mu {mu}: {row}", flush=True)
print("free-standing platform on rubber feet on a RIGID ground: ballast (kg) on top of the 7.8 kg MDF platform")
for tn, cb in TIERS.items():
    for mu in (0.5, 0.8):
        def ok(b):
            sh = rt.sheet_v2(robot, 0.72, False, lambda X_, Y_: [], mu, mass_per_m2=rt.MDF)
            sh.masses += [(sx * 0.33, sy * 0.35, 0.05, b / 4) for sx in (-1, 1) for sy in (-1, 1)]; sh.Wtot = sum(m[3] for m in sh.masses) * sf.G
            return all(sf.assess(sh, c, s)["free"]["PASS"] for _, s, c in cb)
        lo, hi = 0.0, 200.0
        if ok(0.0): b = 0.0
        else:
            for _ in range(25):
                mid = 0.5 * (lo + hi); hi, lo = (mid, lo) if ok(mid) else (hi, mid)
            b = hi
        R["platform"][f"{tn} | feet mu {mu}"] = round(b, 1); print(f"  {tn:40s} feet mu {mu}: ballast {b:.1f} kg", flush=True)
json.dump(R, open(rt.OUT / "antitip_rt_follower.json", "w"), indent=1)
