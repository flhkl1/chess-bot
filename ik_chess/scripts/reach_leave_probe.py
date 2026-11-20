"""Why can (or can't) an arm leave its parking pose?  python reach_leave_probe.py SET_OR_BASE SQUARE_MM [--border-mm 25] [--tag T]
For each robot: parking pose, ready pose (the planner's own search), and for every via-chain Skills.leave_home tries, the clearance along the joint path with the
limiting pair. Prints one JSON line per (robot, chain) plus a summary; this is the probe for issue #113 (55 mm boards: black arm cannot leave home)."""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import piece_sets as ps
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld

name, sq_mm = sys.argv[1], float(sys.argv[2])
args = sys.argv[3:]
border = float(args[args.index("--border-mm") + 1]) * 1e-3 if "--border-mm" in args else 0.025
seed = int(args[args.index("--seed") + 1]) if "--seed" in args else 3
if name in ps.SPECS:
    L = ps.layout_for_set(name, "long", square_mm=sq_mm, border=border)
else:
    L = layout_for(sq_mm * 1e-3, "long", border=border, two_robots=True, near_gap=0.100 if border <= 0.040 else 0.113, piece_set=name)
w = SimWorld(L, seed=seed, arm="long", offset_frac=0.10)
w.reset_arms()
out = dict(set=name, square_mm=sq_mm, border_mm=border * 1e3, king_h_mm=None, robots=[])
for k in range(2):
    lines = []
    mo = Skills(w, k, log=lines.append)
    q0 = mo.q_now()
    rec = dict(robot=k, home=np.round(w.home_q[k], 3).tolist(), home_clear_mm=round(mo.cl.min_dist(q0) * 1000, 2))
    try:
        r = mo.ready_pose().copy()
        rec["ready"] = np.round(r, 3).tolist()
        rec["ready_log"] = lines[-1] if lines else None
        rec["ready_clear_mm"] = round(mo.cl.min_dist(r) * 1000, 2)
    except Fail as e:
        rec["ready_fail"] = str(e)
        out["robots"].append(rec)
        continue
    r[5], r[4] = q0[5], q0[4]
    chains = []
    for ci, mid in enumerate(mo._mids(q0, r)):
        pts, prev = [], q0
        for q in mid + [r]:
            pts += mo._joint_path(prev, q)
            prev = q
        worst, who, at = 9.0, None, None
        for i, q in enumerate(mo.densify(pts)):
            d, wh = mo.cl.min_dist(q, detail=True)
            if d < worst:
                worst, who, at = d, wh, i
        chains.append(dict(chain=ci, via=[np.round(m, 2).tolist() for m in mid], worst_mm=round(worst * 1000, 2), who=None if who is None else [str(x) for x in who], at_idx=at, n=len(pts)))
    rec["chains"] = chains
    rec["leave_ok"] = any(c["worst_mm"] >= mo.min_clear * 1000 for c in chains)
    out["robots"].append(rec)
print(json.dumps(out, default=float))
