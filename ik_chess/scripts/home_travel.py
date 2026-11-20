"""How far does the gripper have to go from the home pose?  python home_travel.py   (issue #113: the user's complaint was that the reset trip is WAY too far)
For the park (side) pose and the centred home: TCP straight-line distance from home to the hover point (board top + 0.09 m) above every square, farthest and mean; to the ready pose;
the joint-space largest move to the ready pose, and the minimum-jerk trip time (restpose.trip_time)."""
import json, os, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
os.environ["IK_HOME"] = "center"
from ik_chess import restpose as R
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.world import SimWorld

L = layout_for(0.057, "long", two_robots=True, border=0.025)
w = SimWorld(L, seed=3, arm="long")
out = {}
for k in (0, 1):
    mo = Skills(w, k, log=lambda *a: None)
    ready = mo.ready_pose()
    sqs = [f + r for f in "abcdefgh" for r in "12345678"]
    hov = np.array([[*L.square_xy(s), L.board_top + 0.09] for s in sqs])
    row = {}
    for name, q in (("park (side)", w.park_q[k]), ("centred", w.home_q[k])):
        tcp = mo.kin.fk(np.asarray(q)[:5])[0]
        d = np.linalg.norm(hov - tcp, axis=1)
        row[name] = dict(tcp=np.round(tcp, 3).tolist(), farthest_sq=sqs[int(d.argmax())], farthest_mm=round(float(d.max() * 1000)), mean_mm=round(float(d.mean() * 1000)),
                         to_ready_mm=round(float(np.linalg.norm(mo.kin.fk(ready[:5])[0] - tcp) * 1000)), joint_move_to_ready_rad=round(float(np.abs(np.asarray(q)[:4] - ready[:4]).max()), 2),
                         trip_s=round(R.trip_time(np.asarray(q), ready), 2))
    out[f"robot{k}"] = row
print(json.dumps(out, indent=1))
