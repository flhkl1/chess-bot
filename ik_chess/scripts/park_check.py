"""Check candidate PARKING poses of the long arm inside the runner's lift floor (planner -7 deg), pan 0 (faces forward): self-collision, floor, clearance to board/pieces/base/camera stand, the planner's
clearance along the path from the READY pose to the pose and back (the same Skills.cl the runner uses), spring force, holding torque, power-off fall (limp_sim).  Layout: the nov21 team board (27.25 mm squares) with the
long arm at the scorecard's near gap 230 mm.   python ik_chess/scripts/park_check.py -> results/structural/park_check.json"""
import json, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
from ik_chess import restpose as R
from ik_chess.arm import STALL
from ik_chess.motion import Skills

rad = np.deg2rad
import chess
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
L = layout_for(0.02725, "long", near_gap=0.230, border=0.010, two_robots=False, piece_set="slim")        # the nov21 team board with the slim piece set (scorecard cell long team27 slim: the measured set is a piece_profiles file)
w = SimWorld(L, seed=3, arm="long"); w.setup(chess.Board())
geo, sp = R.Geo(w), R.Spring("long")
m = Skills(w, 0); ready = m.ready_pose()
cands = {"A lift 3, elbow 57, wrist 85": [0, 3, 57, 85], "B lift 0, elbow 60, wrist 90": [0, 0, 60, 90], "C lift 8, elbow 70, wrist -85": [0, 8, 70, -85], "D lift 3, elbow 40, wrist 85": [0, 3, 40, 85],
         "E lift 5, elbow 57, wrist 95 (scan best, at the wrist stop)": [0, 5, 57, 95], "F lift -7 (floor), elbow 60, wrist 85": [0, -7, 60, 85],
         "LONG_REST_Q (lift -52, elbow 83, wrist -90): the folded rest on the spring post": [0, -52, 83, -90], "Jack's runner park (pan -90, lift -4, elbow 72, wrist -75)": [-90, -4, 72, -75]}
cands["READY hover pose of this layout (the planner's own, lift floor of this build)"] = "ready"
out = {}
for nm, p in cands.items():
    q = np.array(ready, float) if isinstance(p, str) else np.array([rad(p[0]), rad(p[1]), rad(p[2]), rad(p[3]), 0.0, 0.3])
    if isinstance(p, str):
        p = [round(float(np.degrees(x)), 1) for x in q[:4]]
    R.set_poses(w, [q])
    r = dict(q_deg=p, self_col=bool(R.self_collision(w, 0, geo)), zmin_mm=round(geo.zmin(0) * 1000, 1))
    c, cls = R.clearance(w, 0, geo); r["clear_mm"], r["clear_to"] = round(c * 1000, 1), cls
    r["stand_mm"] = round(R.stand_clearance(w, geo, 0) * 1000, 1)
    tau = R.hold_torque(w, 0, sp) / STALL
    r["hold_frac_stall"] = np.round(np.abs(tau), 3).tolist()
    L, F = sp.tendon(q[1]); r["spring_len_mm"], r["spring_N"] = round(L * 1000, 1), round(float(F), 1)
    try:
        worst = 1.0
        for qq in m.densify([q] + m._joint_path(q, ready)):
            d = m.cl.min_dist(qq); worst = min(worst, d)
        r["planner_path_min_clear_mm_to_ready"] = round(worst * 1000, 1)
    except Exception as e:
        r["planner_path"] = f"error {e}"
    try:
        res = R.limp_sim(w, [q], sp, geo, friction=0.15, T=8.0)
        r["power_off"] = dict(settled=bool(res["settled"]), touches=sorted(map(str, res["touches"])), min_clear_mm=round(res["min_clear"] * 1000, 1),
                              final_lift_elbow_wrist_deg=np.round(np.degrees(res["final"][0][1:4]), 1).tolist())
    except Exception as e:
        r["power_off"] = f"error {e}"
    out[nm] = r
    print(nm, json.dumps(r), flush=True)
Path(HERE.parents[2] / "results/structural").mkdir(parents=True, exist_ok=True)
(HERE.parents[2] / "results/structural/park_check.json").write_text(json.dumps(out, indent=1))
