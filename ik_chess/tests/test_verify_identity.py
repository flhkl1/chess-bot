"""#334: verify_target must check WHICH piece stands on the target square, not just that some piece does.
A different piece resting on e4 (a neighbour pushed there, a captured piece left there) with the mover somewhere else used to count as success.
Run from ik_chess/: python -m pytest tests/test_verify_identity.py -q   (one long-arm world, about 1 GB)"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.fixture(scope="module", autouse=True)
def _dec10_settings():
    """From the Dec 10 rig branch: this checks the rig's own twin, which plans with the launcher's settings (real/dec10_settings.py). Main's servo-lag
    model (#478) never ran on the arm; with it these moves miss (#615). User 2026-12-14: "fix everything"."""
    from real.dec10_settings import dec10_env
    with dec10_env():
        yield


def _player(seed=3):
    L = layout_for(0.057, "long", two_robots=True, border=0.025)
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.0, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
    b = chess.Board()
    pl.reset(b)
    return L, w, mos, pl, b


def test_a_different_piece_on_the_target_square_is_not_success():
    L, w, mos, pl, b = _player()
    swapped = {}
    for m in mos:
        orig = m.go_home

        def go_home(*a, _orig=orig, **k):
            r = _orig(*a, **k)
            if not swapped:                      # right before the verify: the mover leaves, ANOTHER white pawn stands on e4
                mover = pl.ctx["mover"]
                other = pl.sq2name["d2"]
                w.put(mover, np.array([0.0, -0.30]), 0.0)            # off the board squares (a tray position far from the target)
                w.put(other, L.square_xy("e4"), 0.0)
                swapped["done"] = (mover, other)
            return r
        m.go_home = go_home
    r = pl.play(b, chess.Move.from_uci("e2e4"))
    assert swapped, "the hook never ran: the test did not exercise verify_target"
    assert not r.ok, "verify_target accepted a different piece on e4"
    assert r.phase == "verify_target", (r.phase, r.why)


def test_the_normal_move_still_verifies():
    L, w, mos, pl, b = _player()
    r = pl.play(b, chess.Move.from_uci("e2e4"))
    assert r.ok, (r.phase, r.why)
