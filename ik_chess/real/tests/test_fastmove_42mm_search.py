"""The fast mover's pick search used to stop after the first six grasp poses that clear at the grasp itself: when all six hit a neighbour on the way DOWN (the approach path), the move had no plan although other headings
and tilts were never tried. On the real 42 mm board (calib/board_model_42_live.json, measured on the rig 2026-12-05) that left e.g. PCAChamp1993#5 ply 8 (cxd5, black pawn off d5 to the tray) without a plan.
Now the search goes on with the next headings and tilts when a chunk of six fails the path stage. No clearance threshold is touched (MIN_CLEAR stays 1 mm)."""
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import chess
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
GAMES = ROOT / "ik_chess" / "games" / "world_championships.jsonl"
BOARD = ROOT / "calib" / "board_model_42_live.json"
pytestmark = pytest.mark.skipif(not BOARD.exists(), reason="needs calib/board_model_42_live.json")


@pytest.fixture(scope="module")
def session():
    os.chdir(ROOT)
    from real import cli, fastmove as FM
    args = SimpleNamespace(config="calib/ik_real_long.json", board_model=str(BOARD), robot_color=None, port=None, record=None, slow=False, execute=False, hover=False,
                           allow_nominal_board=False, no_cameras=True, cameras_only=False, no_recogniser=True)
    s = cli.build(args)
    FM.PLAN_BUDGET_S = 12.0
    return s


def _plan(s, game_id, ply):
    from real import fastmove as FM
    g = next(json.loads(l) for l in GAMES.read_text().splitlines() if json.loads(l)["id"] == game_id)
    board, taken = chess.Board(), []
    for u in g["uci"][:ply]:
        mv = chess.Move.from_uci(u)
        if board.is_capture(mv):
            pc = board.piece_at(mv.to_square) if not board.is_en_passant(mv) else board.piece_at(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
            taken.append((pc.color == chess.WHITE, pc.symbol().upper()))
        board.push(mv)
    s.twin.w.capture_order = list(taken)
    q = np.asarray(s.twin.ready_q(), float)
    return FM.plan(s.twin, board, chess.Move.from_uci(g["uci"][ply]), q, s.cfg, cap_plan_time=False)


@pytest.mark.parametrize("game_id,ply", [("PCAChamp1993#5", 8), ("WorldChamp1957#21", 8), ("WorldChamp1984#10", 10)])
def test_a_capture_whose_first_six_poses_hit_a_neighbour_on_the_way_down_gets_a_plan(session, game_id, ply):
    p = _plan(session, game_id, ply)
    assert len(p.traj) > 10
