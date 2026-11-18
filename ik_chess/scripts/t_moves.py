"""One move of any type on a given position. python t_moves.py "<fen>" e7e5 [oracle|nowrist|wrist] [-v]
env: IK_ARM (stock|extended), IK_SQ (square, m), IK_SEED, IK_VIDEO=out.mp4"""
import os, sys
from pathlib import Path
import numpy as np, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.geometry import layout_for
fen, uci = sys.argv[1], sys.argv[2]
mode = sys.argv[3] if len(sys.argv) > 3 and not sys.argv[3].startswith("-") else "oracle"
board = chess.Board(fen); mv = chess.Move.from_uci(uci)
ARM = os.environ.get('IK_ARM', 'extended'); SQ = float(os.environ.get('IK_SQ', '0.040'))
L = layout_for(SQ, ARM, robot_white=board.turn)
w = SimWorld(L, seed=int(os.environ.get('IK_SEED', 3)), offset_frac=0.25, arm=ARM)
q, *_ = w.kin.solve([0.0, 0.17, 0.15], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
w.srv.set_pose(np.append(q, 0.6))
mo = Skills(w, log=(print if "-v" in sys.argv else None))
p = Player(w, mo, mode); p.reset(board)
print("sanity", w.sanity())
rec = None
if os.environ.get("IK_VIDEO"):
    from ik_chess.record import Recorder
    rec = Recorder(w, os.environ["IK_VIDEO"], cam="threeq")
print(p.play(board, mv))
if rec: rec.close()
