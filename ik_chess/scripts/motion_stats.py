"""Motion statistics of one move (e7e5 + clock + home) with/without the torque-feasibility limit.
python scripts/motion_stats.py ARM [--no-torque]"""
import sys, json, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import Servo, TorqueModel
from ik_chess.geometry import default_square, layout_for
from ik_chess.metrics import MotionStats
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld
arm = sys.argv[1]
Servo.TORQUE_LIMITED = "--no-torque" not in sys.argv
L = layout_for(default_square(arm), arm, border=0.025)
w = SimWorld(L, seed=3, arm=arm); w.reset_arms()
ms = MotionStats(w.srv)
mo = Skills(w); p = Player(w, mo, "oracle"); b = chess.Board(); b.push_san("e4"); p.reset(b)
tm = TorqueModel(w.m, w.meta, 0)
ratios = []
w.srv.hooks.append(lambda s: ratios.append(0))          # placeholder
r = p.play(b, chess.Move.from_uci("e7e5"))
terr = max(float(np.abs(np.array(a) - np.array(b)).max()) for a, b in zip(ms.qc, ms.qm))
s = ms.summary(); s['max_tracking_err_rad'] = terr; s.update(arm=arm, torque_limited=Servo.TORQUE_LIMITED, ok=r.ok, err_mm=r.err_mm, timeline=r.timeline)
# torque of the commanded path actually executed (all ticks)
t = np.arange(len(ms.qc)) * w.srv.dt
tau = tm.profile(t, np.array(ms.qc)); s["peak_torque_over_stall"] = float(np.abs(tau).max() / 2.94); s["peak_torque_per_joint_Nm"] = np.abs(tau).max(0).round(2).tolist()
print(json.dumps(s, default=float))
