"""#220 M3: moves the fixed station cannot serve are served by sliding the carriage to the shortest stop that reaches (opt-in Skills.enable_slides). Each case builds a world (1.5 GB): run through dibs."""
import sys
from pathlib import Path

import chess
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_rail_planner import b_layout  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def play_slides(uci, fen=chess.STARTING_FEN):
    w = SimWorld(b_layout(True), seed=7, arm="ext:140,150", offset_frac=0.0)
    b = chess.Board(fen)
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    ch = mo.enable_slides()
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    xs = []
    radr = mo.rb["rail"]["qadr"]
    mo.srv.hooks.append(lambda srv: xs.append(float(w.d.qpos[radr])))
    r = pl.play(b, chess.Move.from_uci(uci), clock=False)
    return r, w, mo, ch, xs


@pytest.mark.parametrize("uci", ["g1f3", "h2h4"])
def test_a_move_the_station_refuses_is_served_by_a_slide(uci):
    r, w, mo, ch, xs = play_slides(uci)
    assert r.ok, (uci, r.phase, r.why)
    assert max(xs) - min(xs) > 0.02                               # the carriage really moved
    assert any(slide > 0 for _, _, slide, _ in ch.log), ch.log     # a stop was chosen away from the station
