"""No clock, so the commit point of a move is the verified release of the piece on its destination square (FIDE 3.7 / 4.7: the move is made when the piece is released).
After it no failure may re-run pick or place (that would be a second move); only the go_home leg may be retried (user order 2026-12-05 via main, PR #483).
A go_home failure is injected right after the put-down: pick and place must each run exactly once, and the retry must succeed on go_home alone.
One world (about 1 GB): run through dibs."""
import sys
from pathlib import Path

import chess
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.fixture(scope="module")
def run():
    L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "oracle")
    b = chess.Board()
    pl.reset(b)
    calls = dict(pick=0, place=0, go_home=0, injected=0, placed=False)
    for mo in mos:
        def wrap(name, _o):
            def f(*a, **k):
                if name == "go_home" and calls["placed"] and calls["injected"] < 1:
                    calls["injected"] += 1
                    raise Fail("forced", "scripted go_home failure right after the put-down")
                calls[name] += 1
                out = _o(*a, **k)
                if name == "place":
                    calls["placed"] = True
                return out
            return f
        for n in ("pick", "place", "go_home"):
            setattr(mo, n, wrap(n, getattr(mo, n)))
    r, nre = pl.play_with_retries(b, chess.Move.from_uci("e2e4"), 3)
    return dict(r=r, nre=nre, calls=calls, pl=pl, w=w)


def test_a_go_home_failure_after_the_release_is_retried_without_a_second_pick_or_place(run):
    c = run["calls"]
    assert c["injected"] == 1, "the scripted go_home failure never happened (the test does not test anything)"
    assert c["pick"] == 1 and c["place"] == 1, f"pick/place re-ran after the commit point: {c}"
    assert run["nre"] == 1, f"expected exactly one failed attempt (the go_home leg), got {run['nre']}"


def test_the_move_ends_ok_and_the_piece_stays_on_its_square(run):
    r, w = run["r"], run["w"]
    assert r.ok, f"{r.phase}: {r.why}"
    assert w.L.square_of_xy(w.pos(run["pl"].sq2name["e4"])[:2]) == "e4"
