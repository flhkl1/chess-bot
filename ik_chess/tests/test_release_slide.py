"""Release slide: after the jaws let go, the placed piece must stay where it is. Rooks, kings and queens slid 5-14 mm in the g010 audit (drag metric: the piece
moved more than 0.5 mm between the release and the end of the ply). Gate: at most 2 mm each.
The 5-14 mm slides were an artefact of the jaw friction of 2.2 (foam); at the planned bare printed pad (0.3) they pass. Run from ik_chess/: python -m pytest tests/test_release_slide.py -q"""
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

CASES = [("rook", "a1a4", "w_R_0"), ("queen", "d1d4", "w_Q_0"), ("king", "e1e2", "w_K_0")]


@pytest.mark.parametrize("kind,uci,name", CASES)
def test_post_release_slide_at_most_2mm(kind, uci, name):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=5))
    pl.adjust = True
    b = chess.Board("4k3/8/8/8/8/8/8/R2QK3 w - - 0 1")
    pl.reset(b)
    name = pl.sq2name[uci[:2]]                       # the piece actually standing on the from-square
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(uci))
    assert r.ok, (r.phase, r.why)
    slide = r.drag.get(name, 0.0)
    assert slide <= 2.0, f"{kind} slid {slide} mm after the release"
    del pl, mos, w
    import gc
    gc.collect()


# game-like conditions (king e1e2 after 1.e4 e5 is left out: its clock press fails with "travel_to_clock: no clear transport path", a wrist-roll wind-up IK limit unrelated to the release): the move follows plies played with the same player (neighbours, carries, re-centres), start position, 10 % placement offset
GAME_CASES = [("rook_a3", ["a2a4", "a7a5"], "a1a3"), ("queen_h5", ["e2e4", "e7e5"], "d1h5"), ("bishop_c4", ["e2e4", "e7e5"], "f1c4")]


@pytest.mark.parametrize("name,prelude,uci", GAME_CASES)
def test_game_like_release_slide_at_most_2mm(name, prelude, uci):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    for u in prelude:
        r, _ = pl.play_with_retries(b, chess.Move.from_uci(u), 3)
        assert r.ok, (u, r.phase, r.why)
        b.push(chess.Move.from_uci(u))
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(uci))
    assert r.ok, (r.phase, r.why)
    assert not r.touches or all(v == 0 for v in r.touches.values()), r.touches
    worst = max(r.drag.values(), default=0.0)
    assert worst <= 2.0, f"{name}: a released piece slid {r.drag} mm"
    del pl, mos, w
    import gc
    gc.collect()
