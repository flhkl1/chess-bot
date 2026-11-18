import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
fen, uci = sys.argv[1], sys.argv[2]
mode = sys.argv[3] if len(sys.argv) > 3 else "oracle"
board = chess.Board(fen); mv = chess.Move.from_uci(uci)
import os
from ik_chess.geometry import layout_for
ARM = os.environ.get('IK_ARM', 'stock'); SQ = float(os.environ.get('IK_SQ', '0.0309'))
w = SimWorld(layout_for(SQ, ARM), seed=3, offset_frac=0.25, arm=ARM)
q, *_ = w.kin.solve([0.0, 0.17, 0.15], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
w.srv.set_pose(np.append(q, 0.6))
mo = Skills(w, log=(print if "-v" in sys.argv else None))
p = Player(w, mo, mode); p.reset(board)
print(p.play(board, mv))
