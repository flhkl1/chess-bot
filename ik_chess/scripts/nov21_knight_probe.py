"""Knight grasp height vs neighbour clearance (reach agent: f7 knight 2.13 mm at the lowered height, 5.75 mm at the higher one). Does a different yaw / tilt / height help? The planner already searches every yaw and tilt; this prints the
best result per knight grasp height for a knight on f7 (pawns on e7, g7; bishop f8 ... of the start position) and on b8 / g8."""
import sys
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
import nov21_validate as V  # noqa: E402
from ik_chess import motion as mo  # noqa: E402
from ik_chess.geometry import PIECE_SETS  # noqa: E402

cfg, bm, s, rng = V.build("clean", 1, str(ROOT / "calib" / "ik_real.json"))
tw = s.twin
pset = tw.L.piece_set
kr = PIECE_SETS["kripner"]["knight"]["h"]; me = PIECE_SETS[pset]["knight"]["h"]
FENS = {"f7": "rnbqkb1r/pppppnpp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1", "b8": chess.STARTING_FEN, "g8": chess.STARTING_FEN}
for sq, fen in FENS.items():
    b = chess.Board(fen)
    tw._offsets = {}
    tw._begin(s._sim_q.copy(), b)
    name = tw.player.sq2name[sq]
    c = np.asarray(tw.L.square_xy(sq), float)
    for h in (0.014, 0.0155, 0.017, 0.0175, 0.019, 0.020, 0.022):
        mo.GRASP_H["knight"] = (h + 0.013) * kr / me
        tw.mo.at_home = False
        seed = tw.mo.ready_pose()[:5]
        p = tw.mo.plan_descent(name, c, seed, tw.mo.z_top)
        if p is None:
            print(f"{sq} h={1000 * h:5.1f} mm: no IK-feasible grasp"); continue
        print(f"{sq} h={1000 * h:5.1f} mm: blocked={bool(p.get('blocked'))} clear={1000 * p['clear']:.2f} nb={1000 * min(p.get('nb', 1.0), 1.0):.2f} yaw={np.degrees(p['yaw']):.0f} tilt={p['tilt']} rg={1000 * p['rg']:.1f}", flush=True)
