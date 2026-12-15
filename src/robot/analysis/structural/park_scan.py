"""Lowest-heat parking poses of the long arm (torque on, nothing touched): scan lift, elbow, wrist for the least servo copper loss, with the lift floor of the runner (-7 deg planner frame) and the elbow range of the
calibrated long arm (<= 78 deg, DEC3).  Heat proxy = sum over joints of (0.15 + 2.7 |tau|/2.94)^2 W (ik_chess/thermal.py parameters).  Collision with the base/board/camera is NOT checked here.
  STRUCT_PLA_MASSES=1 STRUCT_SPRING=measured python park_scan.py -> results/structural/park_scan.json"""
import json, sys
import numpy as np
sys.argv = ["x"]
import stability_whole as sw
from common import RESULTS, STALL_NM
arm = sw.Arm(0.06, ext=(140.0, 150.0))
rad = np.deg2rad
rows = []
for lift in range(-7, 31, 3):
    for el in range(-95, 79, 4):
        for wr in range(-95, 96, 10):
            q = np.array([0.0, rad(lift), rad(el), rad(wr)])
            t = np.abs(arm.eval(q)[2]) / STALL_NM
            P = float(sum((0.15 + 2.7 * x) ** 2 for x in t[1:]))
            tcp = arm.d.site_xpos[arm.sid].copy()
            rows.append((P, lift, el, wr, [round(float(x), 3) for x in t[1:]], [round(float(v) * 1000) for v in tcp]))
rows.sort(key=lambda r: r[0])
def ok(r):
    return 60 < r[5][2] <= 250 and np.hypot(r[5][0] - 39, r[5][1]) > 60            # TCP between 60 and 250 mm above the sim base (the anti-tip rule: TCP <= 250 mm outside transit), not on top of the base (crude)
good = [r for r in rows if ok(r)][:12]
out = {"best_overall_no_clearance_check": rows[:5], "best_with_crude_tcp_filter": good, "note": "tuple: (heat proxy W, lift, elbow, wrist deg, torque fraction shoulder/elbow/wrist, TCP x y z mm in the sim base frame)"}
(RESULTS / "park_scan.json").write_text(json.dumps(out, indent=1))
for r in good[:8]:
    print(r)
print("best overall", rows[0])
