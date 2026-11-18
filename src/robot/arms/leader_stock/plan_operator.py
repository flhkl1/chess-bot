#!/usr/bin/env python3
"""Step 1: the scripted "operator". The IK planner of ik_chess plans a move for the LONG follower (57 mm board, 25 mm border); the joint targets it sends
every control tick (50 Hz, radians) are the joint angles the operator's hands put on the STOCK leader (a person watching the follower's gripper reaches
the same joint angles; the leader's own link lengths never enter).  Output: results/leader_stock/operator_<case>.npz.

  IK_CHESS_ROOT=<ik-chess checkout> MUJOCO_GL=osmesa python plan_operator.py e7e5 h8h5 a8a5
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
common.import_ik()
import chess  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

OUT = common.REPO / "results" / "leader_stock"
START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1"
NO_H = "rnbqkbnr/ppppppp1/8/8/8/8/PPPPPPP1/RNBQKBNR b KQkq - 0 1"      # h-pawns gone: the h8 rook has a free file
NO_A = "rnbqkbnr/1ppppppp/8/8/8/8/1PPPPPPP/RNBQKBNR b KQkq - 0 1"
CASES = {"e7e5": (START, "e7e5"), "h8h5": (NO_H, "h8h5"), "a8a5": (NO_A, "a8a5"), "a8a6": (NO_A, "a8a6"), "h8h6": (NO_H, "h8h6"), "h8h7": (NO_H, "h8h7")}
ARM, SQ, BORDER, SEED = "long", 0.057, 0.025, 11


def make_world(fen, seed=SEED):
    b = chess.Board(fen)
    L = layout_for(SQ, ARM, robot_white=True, border=BORDER)       # robot on white's side: rank 1 nearest, a8 / h8 are the far corners
    w = SimWorld(L, seed=seed, arm=ARM, knight_tidy=True)
    w.reset_arms()
    return b, L, w


def plan(name):
    fen, uci = CASES[name]
    b, L, w = make_world(fen)
    mo = Skills(w, 0)
    pl = Player(w, mo, "wrist", refiner=Refiner(w))
    pl.robot_for = lambda white: 0            # the single arm moves both colours' pieces here (we only care about reach)
    pl.adjust = True
    pl.reset(b)
    q = [w.srv.q_cmd.copy()]
    w.srv.hooks.append(lambda s: q.append(s.q_cmd.copy()))
    r = pl.play(b, chess.Move.from_uci(uci))
    OUT.mkdir(parents=True, exist_ok=True)
    if r.ok:                                  # only successful plans become operator trajectories
        np.savez_compressed(OUT / f"operator_{name}.npz", q_cmd=np.array(q), dt=w.srv.dt, fen=fen, uci=uci, seed=SEED)
    res = dict(case=name, ok=r.ok, why=r.why, err_mm=r.err_mm, sim_s=r.sim_s, max_tilt=r.max_tilt, knocked=r.knocked, ticks=len(q))
    print(json.dumps(res, default=float), flush=True)
    return res


if __name__ == "__main__":
    for n in sys.argv[1:] or list(CASES):
        plan(n)
