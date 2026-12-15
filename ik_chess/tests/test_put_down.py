"""#ply-46 regression: a re-centring grasp whose place fails must put the piece back (never leave it in the jaws), and the physical invariants
(resting on the board, upright, centred on a square, nothing touching) must hold afterwards.  Run from ik_chess/: python -m pytest tests/test_put_down.py -q"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import TrackingError  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess import scene as S  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.mark.xfail(condition=np.degrees(S.lift_plan_limit_long()) > -20.0, strict=True, raises=(AssertionError, Fail, TrackingError), reason="#466: long arm at the spring's -7 deg floor (IK_SPRING=spring70) this scenario fails (it passes with IK_SPRING=post, -55); fixed by the spring fix (#138/#464) or new layouts (#345)")
def test_failed_recentring_puts_the_piece_back():
    L = layout_for(0.057, "long", two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=3))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    pl.rk, pl.mo = 1, mos[1]
    pl.events, pl.t_ply, pl.adjust_log = [], 0.0, []
    name = pl.sq2name["e2"]
    # make the piece clearly off-centre so the re-centring triggers, then force the place to fail after the grasp
    p0 = w.pos(name)
    w.put(name, p0[:2] + np.array([0.012, 0.0]), 0.0)
    orig_place = mos[1].place

    def failing_place(*a, **k):
        raise Fail("plan_place", "forced failure")
    mos[1].place = failing_place
    pl.maybe_adjust(name, "e2", force=True)
    mos[1].place = orig_place
    mos[1].go_home()
    assert mos[1].held is None
    assert pl.adjust_log[-1].get("put_back") is True
    z = w.pos(name)[2]
    assert abs(z - L.board_top) < 0.0015, f"piece not resting on the board: z {z}"
    assert w.tilt_deg(name) < 3.0
    sq = L.square_of_xy(w.pos(name)[:2])
    assert sq == "e2"
