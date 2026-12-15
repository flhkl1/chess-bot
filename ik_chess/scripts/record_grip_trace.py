"""Demo videos (pawn grip height, PR #217): record ONE pawn move e2 -> c4 (polyhaven_staunton, long arm, 57 mm squares, pad friction mu 0.8 via IK_JAW_MU, jaw heading forced to --jaw-yaw)
with the planner's OWN grasp height of the worktree --root (old table before PR #217, the measured table after), as a replayable trace. The slip / tilt numbers come from simtest.band.one_trial's own diagnostics.
    python record_grip_trace.py --root WORKTREE --out OUT.trace.npz [--jaw-yaw 270]"""
import argparse, json, os, sys, time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--root", required=True); ap.add_argument("--out", required=True); ap.add_argument("--jaw-yaw", type=float, default=270.0); ap.add_argument("--mu", default="0.8"); ap.add_argument("--tcp-mm", type=float, default=None, help="force the grasp TCP height (mm above the base) instead of the planner's own choice"); ap.add_argument("--every", type=int, default=4)
a = ap.parse_args()
ROOT = Path(a.root).resolve()
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ["IK_JAW_MU"] = a.mu
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "src")]
import numpy as np

from ik_chess.motion import Skills
from ik_chess.record import Trace
from simtest import band

w = band.build_world("polyhaven_staunton", "long", 5)
L = w.L
real_sq = {n: w.square_of(n) for n in w.names if n.startswith("w_P_") and w.meta["piece_start"].get(n)}
name = min([n for n, q in real_sq.items() if q], key=lambda n: abs("abcdefgh".index(real_sq[n][0]) - 3.5))
start_sq, dst_sq = real_sq[name], band.OPEN_SQ[0]
w.reset_arms()
w.put(name, L.square_xy(start_sq), 0.0)
mo = Skills(w, 0)
mo.gh_bias = 0.0
base = mo.spec(name)[1]
if a.tcp_mm is not None:
    mo.gh_bias = a.tcp_mm / 1000.0 - base
mo.yaw_order = lambda yaws_, xy=None, f=np.deg2rad(a.jaw_yaw): np.array([f])
tr = Trace(w, every=a.every)
tr.attach_skills([mo])
tr.caption = f"{name}: {start_sq} to {dst_sq}"
t0 = time.time()
r = band.one_trial(w, lambda: mo, mo, name, w.pos(name)[:2], L.square_xy(dst_sq), dst_sq)
ok, why = r[0], r[1]
diag = r[3] if len(r) > 3 else {}
err = float(np.linalg.norm(np.asarray(w.pos(name)[:2]) - np.asarray(L.square_xy(dst_sq))[:2]))
res = dict(piece=name, start=start_sq, dst=dst_sq, ok=bool(ok), phase="", why=str(why), tcp_mm=round(1000 * mo.spec(name)[1], 1), planner_base_mm=round(1000 * base, 1), placed_off_mm=round(1000 * err, 1), diag={k: (round(v, 2) if isinstance(v, float) else v) for k, v in diag.items() if not isinstance(v, (list, dict, np.ndarray))},
           frames=tr.frames(), wall_s=round(time.time() - t0), root=str(ROOT), san="pawn move", mu=a.mu, jaw_yaw=a.jaw_yaw)
tr.hold(40)
tr.save(a.out)
Path(a.out + ".json").write_text(json.dumps(res, indent=1))
print(json.dumps(res))
