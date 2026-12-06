"""Castling at jaw mu 0.3: the rook must end on its square (within 5 mm) with nothing touched, for O-O and O-O-O of both colours. The low grasp (gh_bias -16 mm x piece scale) put the pads on the
rook's flared base (contact normals 20-22 deg, above atan(mu) = 17 deg at mu 0.3): the rook squeezed out of the jaws during the lift and the release started ~110 mm off (AlphaZero ply 26).
Run from ik_chess/: python -m pytest tests/test_castle_rook.py -q"""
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

CASES = [("w-O-O", "r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1", "e1g1", "w_R_1", "f1"), ("w-O-O-O", "r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1", "e1c1", "w_R_0", "d1"),
         ("b-O-O", "r3k2r/8/8/8/8/8/8/R3K2R b KQkq - 0 1", "e8g8", "b_R_1", "f8"), ("b-O-O-O", "r3k2r/8/8/8/8/8/8/R3K2R b KQkq - 0 1", "e8c8", "b_R_0", "d8")]


@pytest.mark.parametrize("label,fen,uci,rook,sq", CASES, ids=[c[0] for c in CASES])
def test_castle_rook_holds_and_lands(label, fen, uci, rook, sq):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.1, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board(fen)
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(uci))
    assert r.ok, (r.phase, r.why)
    assert not {k for k, v in r.touches.items() if v > 0}, r.touches
    assert r.err_rook_mm <= 5.0, f"{label}: rook landed {r.err_rook_mm:.1f} mm off its square"
    assert r.retries == 0 if hasattr(r, "retries") else True


# #375: #217's MEASURED sim grasp heights for polyhaven_staunton (mm; assets/sim_grasp_heights.json on sim-grasp-table). With the rook at 26 mm the b-O-O rook approach put the gripper body about 0.5 mm
# inside the king's capsule next to it and the torque guard refused the path ("executed path is -0.7 mm from a piece where the waypoint path had -0.5 mm"); at main's 35 mm it passed.
TABLE_217 = {"rook": 0.026, "bishop": 0.030, "pawn": 0.013, "king": 0.030, "queen": 0.030}


@pytest.mark.parametrize("label,fen,uci,rook,sq", [CASES[2]], ids=["b-O-O"])
def test_castle_rook_b_oo_at_the_measured_table_heights(label, fen, uci, rook, sq):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.1, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    for m in mos:
        m.gh_override.update(TABLE_217)
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board(fen)
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(uci))
    assert r.ok, (r.phase, r.why)
    assert not {k for k, v in r.touches.items() if v > 0}, r.touches
    assert r.err_rook_mm <= 5.0, f"{label}: rook landed {r.err_rook_mm:.1f} mm off its square"
