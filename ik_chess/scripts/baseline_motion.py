import sys, json, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.metrics import MotionStats
w = SimWorld(seed=3)
q, *_ = w.kin.solve([0.0, 0.17, 0.15], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
w.srv.set_pose(np.append(q, 0.6))
ms = MotionStats(w.srv)
mo = Skills(w); p = Player(w, mo, "oracle"); b = chess.Board(); b.push_san("e4"); p.reset(b)
r = p.play(b, chess.Move.from_uci("e7e5"))
print(r); print(json.dumps(ms.summary()))
