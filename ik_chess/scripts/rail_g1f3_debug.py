"""Debug #220: g1f3 with the rail; logs the planner, the carriage x and the held piece around the hop. IK_NOSLIP is read from the environment (0 or 5)."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
import chess
import numpy as np
from test_rail_planner import b_layout  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

w = SimWorld(b_layout(True), seed=7, arm="ext:140,150", offset_frac=0.0)
b = chess.Board()
w.setup(b)
w.reset_arms()
mo = Skills(w, 0, log=lambda s: print("LOG", s, flush=True))
mo.log_ik = True
orig = mo._rail_hop


def hop(x_t, _o=orig):
    n = mo.held
    print(f"HOP target {x_t:.3f} from {w.rail_x(0):.3f}; held {n}", flush=True)
    if n:
        print("  held piece pos", np.round(w.pos(n), 4), "tilt", round(float(w.tilt_deg(n)), 1), "TCP", np.round(w.d.site_xpos[mo.rb['site']], 4), flush=True)
    _o(x_t)
    print(f"  after hop rail_x {w.rail_x(0):.3f}", flush=True)
    for nm in w.names:
        if "w_B" in nm or "w_N" in nm:
            print("  ", nm, np.round(w.pos(nm), 4), flush=True)


mo._rail_hop = hop
pl = Player(w, mo, "oracle")
pl.reset(b)
r = pl.play(b, chess.Move.from_uci("g1f3"))
print("RESULT", r.ok, r.phase, r.why, "knocked", r.knocked, "rail_x", w.rail_x(0), flush=True)
