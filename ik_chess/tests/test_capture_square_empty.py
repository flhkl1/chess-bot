"""A capture whose victim is missing from the board fails the ply cleanly ('verify_victim'); it must not crash the player.
The heavy tier's longer digest game (test_determinism) hit this once the long arm's default lift floor moved to the shoulder mount (PR #610). e2e4 now
succeeds; e7e5 ends 'jaw closed on nothing', so the pawn stays on e7; g1f3 carries the knight to f3. f3e5 (Nxe5) then looked the victim up with
sq2name['e5'] and raised KeyError: 'e5' out of Player.play. The en passant victim had the same unguarded lookup. The real arm's twin rebuilds the board from the
position before every plan and turns any planner exception into a failed plan, so only a sim game that goes on after a failed ply gets here.
One world (about 1 GB), two failed plies that never move the arm. Run from ik_chess/: python -m pytest tests/test_capture_square_empty.py -q"""
import sys
from pathlib import Path

import chess
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

CASES = {
    # what is physically on the board, the game record, the move: the knight reached f3 but ...e5 never happened (the pawn is still on e7)
    "capture": ("4k3/4p3/8/8/8/5N2/8/4K3 w - - 0 1", "4k3/8/8/4p3/8/5N2/8/4K3 w - - 0 1", "f3e5", "e5"),
    # the record has ...d5 (en passant is on), the pawn is still on d7
    "en_passant": ("4k3/3p4/8/4P3/8/8/8/4K3 w - - 0 1", "4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 1", "e5d6", "d5"),
}


@pytest.fixture(scope="module")
def player():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    return Player(w, [Skills(w, k) for k in range(2)], "wrist", refiner=Refiner(w, 0.0, 0.0, seed=3))


@pytest.mark.parametrize("case", sorted(CASES))
def test_a_capture_whose_victim_is_missing_fails_the_ply_instead_of_raising(player, case):
    physical, record, uci, victim_sq = CASES[case]
    player.reset(chess.Board(physical))
    assert victim_sq not in player.sq2name and uci[:2] in player.sq2name
    board = chess.Board(record)
    mv = chess.Move.from_uci(uci)
    assert board.is_legal(mv) and (board.is_en_passant(mv) == (case == "en_passant"))
    q0 = [s.q_now().copy() for s in player.skills]
    res = player.play(board, mv)
    assert not res.ok
    assert res.phase == "verify_victim" and victim_sq in res.why, (res.phase, res.why)
    assert all(abs(s.q_now() - q).max() < 1e-6 for s, q in zip(player.skills, q0)), "an arm moved for a capture that cannot be made"
