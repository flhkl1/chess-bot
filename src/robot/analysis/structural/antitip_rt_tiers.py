"""Red-team follow-up, finding 5 / 6: the same external loads split into tiers, desk-as-ground ballast and free-standing platform mass.  python antitip_rt_tiers.py"""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import antitip_rt as rt, stability_fix as sf

fol, led, robot, Z = rt.sets()
T1 = [("static", 2.0, [(0, fol["static"][0])]), ("e7-e5", 2.0, [(0, fol["operating e7-e5"][0])]), ("AlphaZero", 2.0, [(0, fol["operating AlphaZero"][0])]), ("leader static", 2.0, [(0, led["static"][0])])]
T2 = [("leader hand 6 N", 2.0, [(0, led["hand 6 N [work set]"][0])]), ("leader hand 10 N", 2.0, [(0, led["hand 10 N [work set]"][0])])]
T3 = [("follower human 30 N", 1.5, [(0, fol["human 30 N push/pull [work set]"][0])]), ("leader hand 30 N", 1.5, [(0, led["hand 30 N [work set]"][0])])]
TIERS = {"T1 operating": T1, "T1+T2 + reachable leader hand 10 N": T1 + T2, "T1+T2+T3 + human 30 N faults (SF 1.5)": T1 + T2 + T3}
X, pm = 0.72, rt.MDF * 0.72 * 0.8
R = {"desk": {}, "platform": {}}
print("desk-as-ground: minimum ballast (kg, on the platform corners) for each load tier  [desk kg 15 / 20 / 30]")
for tn, cb in TIERS.items():
    for mu in (0.15, 0.3, 0.5):
        row = []
        for md in (15.0, 20.0, 30.0):
            b = rt.min_ballast(robot, cb, X, pm, mu, md, False); row.append(None if b is None else round(b, 1))
        R["desk"][f"{tn} | floor mu {mu}"] = row
        print(f"  {tn:42s} floor mu {mu}: {row}")
print("free-standing platform on rubber feet (rigid ground): platform + ballast mass needed [mu 0.5 / 0.8]")
for tn, cb in TIERS.items():
    for mu in (0.5, 0.8):
        def ok(b):
            sh = rt.sheet_v2(robot, 0.72, False, lambda X_, Y_: [], mu, mass_per_m2=rt.MDF)
            sh.masses += [(sx * 0.33, sy * 0.35, 0.05, b / 4) for sx in (-1, 1) for sy in (-1, 1)]; sh.Wtot = sum(m[3] for m in sh.masses) * sf.G
            return all(sf.assess(sh, c, s)["free"]["PASS"] for _, s, c in cb)
        lo, hi = 0.0, 200.0
        if ok(0.0): b = 0.0
        elif not ok(hi): b = None
        else:
            for _ in range(25):
                mid = 0.5 * (lo + hi); hi, lo = (mid, lo) if ok(mid) else (hi, mid)
            b = hi
        R["platform"][f"{tn} | feet mu {mu}"] = b
        print(f"  {tn:42s} feet mu {mu}: ballast {('>200' if b is None else round(b, 1))} kg on top of the 7.8 kg MDF platform")
json.dump(R, open(rt.OUT / "antitip_rt_tiers.json", "w"), indent=1, default=float)
