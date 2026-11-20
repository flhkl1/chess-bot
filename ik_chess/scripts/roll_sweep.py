"""Lowest arm point above the floor and the scoped clearances of a parked pose over the whole wrist-roll range (go_home keeps whatever roll the arm had; with the wrist housing on
the roll matters, wristcam agent: nd7 fixture roll 0.915 puts the camera 17 mm below the floor).   python roll_sweep.py SQUARE_M BORDER_M pan lift elbow wrist   (IK_WRIST_HW=1)"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import restpose as R

sq, bd, pan, lift, el, wr = (float(x) for x in sys.argv[1:7])
w = R.make_world("long", sq, bd)
geo = R.Geo(w)
rows = []
for roll in np.arange(-3.1, 3.11, 0.1):
    q = np.array([pan, lift, el, wr, roll, 0.3])
    R.set_poses(w, [q, q])
    c, cls, hb = R.clearance_scoped(w, 0, geo)
    rows.append(dict(roll=round(float(roll), 2), zmin_mm=round(geo.zmin(0) * 1000, 1), clear_mm=round(c * 1000, 1), cls=cls, self=R.self_collision(w, 0, geo)))
bad = [r for r in rows if r["zmin_mm"] < R.FLOOR_MIN * 1000 or r["clear_mm"] < R.CLEAR_MIN * 1000 or r["self"]]
print(json.dumps(dict(pose=[pan, lift, el, wr], worst_zmin_mm=min(r["zmin_mm"] for r in rows), worst_clear_mm=min(r["clear_mm"] for r in rows), bad_rolls=[r["roll"] for r in bad], rows=rows)))
