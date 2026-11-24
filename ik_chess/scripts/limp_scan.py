"""Power-off test of a grid of parked poses (both robots at the same pose).  python limp_scan.py SQUARE_M BORDER_M pan lift "elbows" "wrists"
e.g. limp_scan.py 0.057 0.025 0.0 -0.908 "1.3 1.45 1.6" "-1.5 -1.0 -0.5 0 0.5 1.0 1.5"   One JSON line per pose: touches, travel, final pose, min clearance (issue #113)."""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import restpose as R

sq, bd, pan, lift = (float(x) for x in sys.argv[1:5])
els = [float(x) for x in sys.argv[5].split()]
wrs = [float(x) for x in sys.argv[6].split()]
rolls = [float(x) for x in sys.argv[7].split()] if len(sys.argv) > 7 else [0.0]      # wrist roll (go_home keeps the last move's roll: sweep it)
w = R.make_world("long", sq, bd)
geo, spring = R.Geo(w), R.Spring("long")
for el in els:
    for wr, roll in [(a_, b_) for a_ in wrs for b_ in rolls]:
        q = np.array([pan, lift, el, wr, roll, 0.3])
        R.set_poses(w, [q, q])
        c, cls, hb = R.clearance_scoped(w, 0, geo)
        zmin = geo.zmin(0)
        for fr in (1.0, 0.0):
            r = R.limp_sim(w, [q, q], spring, geo, friction=fr, T=float(__import__("os").environ.get("LIMP_T", "4.0")))
            print(json.dumps(dict(q=q[:5].tolist(), friction=fr, start_clear_mm=round(c * 1000, 1), start_cls=cls, housing_board_mm=round(hb * 1000, 1), zmin_start_mm=round(zmin * 1000, 1), touches=[str(t) for t in r["touches"]], moved=round(max(r["moved"]), 2),
                                  final=[np.round(f[:4], 2).tolist() for f in r["final"]], min_clear_mm=round(r["min_clear"] * 1000, 1), settled=r["settled"], max_height_mm=round(r["max_height"] * 1000))), flush=True)
