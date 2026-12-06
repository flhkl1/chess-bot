"""Does the planner's READY hover fit the long arm's calibrated joint ranges and the runner's safety bound (wrist_flex +-94 deg, planner margin 2.5 deg), and what is the nearest forward ready hover that does?
Layout: nov21 team board (27.25 mm), slim set, long arm near gap 230 mm.  Candidates keep the TCP within 20 mm of READY and the tool pitch (lift+elbow+wrist) within 5 deg.   python ik_chess/scripts/ready_fit.py"""
import json, sys
from pathlib import Path
import chess
import numpy as np
HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
from ik_chess import restpose as R
from ik_chess.arm import STALL
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.world import SimWorld
rad = np.deg2rad
L = layout_for(0.02725, "long", near_gap=0.230, border=0.010, two_robots=False, piece_set="slim")
w = SimWorld(L, seed=3, arm="long"); w.setup(chess.Board())
geo, sp = R.Geo(w), R.Spring("long")
m = Skills(w, 0); ready = np.array(m.ready_pose(), float)
site = w.meta["robots"][0]["site"]
def tcp(q):
    R.set_poses(w, [q]); return w.d.site_xpos[site].copy()
t0 = tcp(ready); p0 = float(np.degrees(ready[1] + ready[2] + ready[3]))
out = {"ready_deg": np.round(np.degrees(ready[:5]), 2).tolist(), "ready_roll_deg": float(np.degrees(ready[4])), "tcp_mm": np.round(t0 * 1000, 1).tolist(), "pitch_deg": round(p0, 1)}
print("READY", out, flush=True)
rows = []
for lift in np.arange(-7, 4.1, 1.0):
    for el in np.arange(-12, 8.1, 1.0):
        for wr in np.arange(80, 91.6, 1.0):
            q = ready.copy(); q[1], q[2], q[3] = rad(lift), rad(el), rad(wr)
            if abs(lift + el + wr - p0) > 5: continue
            d = np.linalg.norm(tcp(q) - t0) * 1000
            if d > 20: continue
            rows.append((d, lift, el, wr))
rows.sort()
print("candidates in the TCP/pitch window:", len(rows), flush=True)
res = []
for d, lift, el, wr in rows[:60]:
    q = ready.copy(); q[1], q[2], q[3] = rad(lift), rad(el), rad(wr)
    R.set_poses(w, [q])
    c, cls = R.clearance(w, 0, geo)
    sc = bool(R.self_collision(w, 0, geo)); tau = np.abs(R.hold_torque(w, 0, sp)) / STALL
    Ls, F = sp.tendon(q[1])
    res.append(dict(tcp_shift_mm=round(float(d), 1), lift=lift, elbow=el, wrist=wr, pitch=round(lift + el + wr, 1), clear_mm=round(c * 1000, 1), clear_to=cls, self_col=sc, hold=np.round(tau[:3], 3).tolist(), spring_pin_mm=round(Ls * 1000, 1), spring_N=round(float(F), 1)))
ok = [r for r in res if not r["self_col"] and r["clear_mm"] >= 30 and r["spring_pin_mm"] >= 80]
out["best_fitting"] = ok[:12]
for r in ok[:12]: print(r, flush=True)
Path(HERE.parents[2] / "results/structural").mkdir(parents=True, exist_ok=True)
(HERE.parents[2] / "results/structural/ready_fit.json").write_text(json.dumps(out, indent=1))
