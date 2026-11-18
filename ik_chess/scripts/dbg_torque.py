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
orig = Servo.run
def run(self, Q6, cap=None, v_scale=1.0):
    t0 = self.t; orig(self, Q6, cap, v_scale)
    print(f"traj n={len(Q6)} dur {self.t - t0:.2f}s minT {self.last_run['L']:.2f} torque ratio max {self.last_torque_ratio:.2f}", flush=True)
Servo.run = run
mo = Skills(w); p = Player(w, mo, "oracle"); b = chess.Board(); b.push_san("e4"); p.reset(b)
r = p.play(b, chess.Move.from_uci("e7e5")); print(r.ok, r.err_mm, r.timeline)
