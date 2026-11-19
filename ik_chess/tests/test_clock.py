"""Chess clock (FIDE Art. 6): countdown in sim time, press only from physics contact, increment, flag, trace replay row.
Run from the repo root: PYTHONPATH=ik_chess python -m pytest ik_chess/tests/test_clock.py -q"""
import chess
import mujoco
import numpy as np
import pytest

from ik_chess import clock
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld


@pytest.fixture(scope="module")
def world():
    L = layout_for(0.057, "long", border=0.025, two_robots=True)
    w = SimWorld(L, seed=1, arm="long")
    w.setup(chess.Board())
    w.reset_arms()
    return w


def _run(w, seconds):
    n = int(round(seconds / w.srv.dt))
    for _ in range(n):
        w.srv.tick(w.srv.q_cmd if w.srv.q_cmd is not None else w.srv.q())


def test_countdown_only_side_to_move(world):
    cc = clock.ChessClock(world, clock.TimeControl(100.0, 5.0))
    _run(world, 4.0)
    assert abs(cc.rem["w"] - 96.0) < 0.05 and cc.rem["b"] == 100.0
    assert clock.fmt(cc.rem["w"]) == "01:36"


def test_no_contact_no_press(world):
    cc = world.chess_clock
    # push the white button down by hand (no robot geom touching): a physics-only depth without gripper contact must not register
    world.d.qpos[world.btn_q["w"]] = -world.L.button_travel
    _run(world, 0.2)
    assert cc.turn == "w" and cc.n_presses == 0


def test_flag_falls_at_zero(world):
    cc = clock.ChessClock(world, clock.TimeControl(1.0, 0.0))
    _run(world, 1.5)
    assert cc.flag["w"] and not cc.flag["b"] and cc.rem["w"] == 0.0


def test_row_and_display(world):
    cc = clock.ChessClock(world, clock.TimeControl(125.0, 0.0))
    row = cc.row()
    assert row.shape == (clock.ROW_N,) and row[0] == 125.0 and row[2] == 1
    disp = clock.Display(world.m)
    disp.apply(row)
    on = [g for i in range(4) for g in disp.g["w"]["seg"][i] if tuple(world.m.geom_rgba[g]) != tuple(np.float32(clock.OFF))]
    assert len(on) == 6 + 5 + 6 + 5          # "02:05": digits 0 2 0 5
