"""How the imaging pose changes the best overhead camera: scan the shoulder pan of the HOME (folded) pose. python imaging_scan.py OUT.json arm square border"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import armgeom
from overhead_pose import arm_keepout, default_board_model, overhead_pose

out, arm, sq, bd = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
armgeom.use_urdf(arm)
q5, jaw = armgeom.pose_q("HOME")
bm = default_board_model(sq, bd, arm=arm)
ko = arm_keepout(arm, bm, (0.0, 0.0))
rows = []
for pan in (0.0, 90.0, -90.0):
    q = np.array(q5, float); q[0] = q5[0] + np.radians(pan)
    o = overhead_pose(bm, arm=arm, keepout_points=ko, imaging_q=list(q) + [jaw])
    rows.append(dict(pan_deg=pan, eye=o["eye_mm"], elev=o["elev_board_centre_deg"], off=o["azimuth_offset_deg"], hidden=o["checks"]["imaging_occlusion"], metrics=o["metrics"], tradeoffs=o["tradeoffs"]))
    print(pan, o["eye_mm"], o["checks"]["imaging_occlusion"]["hidden_squares"], flush=True)
json.dump(rows, open(out, "w"), indent=1)
