import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import Servo
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld
arm = sys.argv[1]
L = layout_for(default_square(arm), arm, border=0.025)
w = SimWorld(L, seed=3, arm=arm); w.reset_arms()
orig = Servo.run_mj
def run(self, Q6, tcp_len=None, t_scale=1.0):
    q0 = self.q_cmd.copy(); t0 = self.t; orig(self, Q6, tcp_len, t_scale)
    d = self.t - t0
    if d > 2.5:
        pts = np.vstack([q0[None], np.asarray(Q6)])
        tm = self._torque_model()
        n = int(d / self.dt) + 1
        # re-evaluate the path as executed: reconstruct from ticks
        print(f"SLOW traj dur {d:.2f}s n={len(Q6)} first {np.round(q0[:5],2)} last {np.round(Q6[-1][:5],2)} max joint step {np.abs(np.diff(pts[:,:5],axis=0)).max():.2f} L {self.last_run}", flush=True)
Servo.run_mj = run
mo = Skills(w); p = Player(w, mo, "oracle"); b = chess.Board(); b.push_san("e4"); p.reset(b)
r = p.play(b, chess.Move.from_uci("e7e5")); print(r.ok, r.timeline)
