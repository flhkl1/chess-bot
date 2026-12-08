import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess, numpy as np, pytest
from pathlib import Path
from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session
from real.tests.test_place_top_545 import RIG, SETUP
from real.tests.test_preclose_settle_566 import WOODEN, E7E5

@pytest.mark.parametrize("pc", [False, True])
@pytest.mark.parametrize("move", ["e7e5", "d7d5"])
def test_probe(pc, move):
    tw = Session(Config(**RIG, setup={**SETUP, **WOODEN, "pad_centre": pc}), load_model(str(Path(__file__).parent / "data" / "board_model_rig42_ruler.json")), DRY, out=lambda *a, **kw: None).twin
    tw.mo.place_top_rel = True
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    b = chess.Board(None); b.set_piece_at(chess.parse_square(move[:2]), chess.Piece(chess.PAWN, chess.BLACK)); b.turn = chess.BLACK
    p = tw.plan_move(b, chess.Move.from_uci(move), np.asarray(lh.traj[-1], float), None)
    w = tw.w
    sq = move[2:]
    pawn = next((n for n in w.names if w.where.get(n) == ("sq", sq)), None)
    err = None if pawn is None else round(1000 * float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy(sq)))), 2)
    print(f"PROBE pad_centre={pc} {move}: ok={p.ok} why={p.why!r} landing_err_mm={err} place_log={tw.mo.place_log[-1:]} grasp_log={tw.mo.grasp_log[-1:]}")
