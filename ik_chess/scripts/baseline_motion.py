"""Motion statistics of one move (e7e5 + clock + home) on the extended arm: time, peak commanded/measured joint speed and
acceleration, share of time standing still. `--stock-old` numbers are in results/ik_chess/baseline_motion.json (old planner)."""
import sys, json, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.metrics import MotionStats
from ik_chess.geometry import layout_for
b = chess.Board(); b.push_san("e4")
w = SimWorld(layout_for(0.04, 'extended'), seed=3, arm='extended'); w.reset_arms()
ms = MotionStats(w.srv)
mo = Skills(w); p = Player(w, mo, "oracle"); p.reset(b)
r = p.play(b, chess.Move.from_uci("e7e5"))
s = ms.summary(); s.update(ok=r.ok, err_mm=r.err_mm, max_tilt=r.max_tilt, timeline=r.timeline)
print(json.dumps(s, default=float))
json.dump(s, open(Path(__file__).resolve().parents[2] / "results" / "ik_chess" / "motion_new_e7e5_extended.json", "w"), default=float, indent=1)
