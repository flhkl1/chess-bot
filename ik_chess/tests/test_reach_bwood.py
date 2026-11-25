"""The B-wood reach study (scripts/reach_bwood.py, PR #315) is reproducible from the repo: the station of each board is its centre x, and a centre square is reachable from the station within 15 degrees.
Run from ik_chess/ through dibs (one world, about 1 GB)."""
import gc
import importlib.util as u
from pathlib import Path

import numpy as np

SP = u.spec_from_file_location("reach_bwood", Path(__file__).resolve().parents[1] / "scripts" / "reach_bwood.py")
RB = u.module_from_spec(SP)
SP.loader.exec_module(RB)


def test_station_of_each_board_is_its_centre_x():
    st = RB.station_x_mm()
    assert len(st) == 8 and st[(1, 0)] == 303.0 and st[(2, 3)] == 2054.0, st


def test_a_centre_square_is_reachable_from_the_station():
    w, L, bd = RB.make(0)
    kin = w.kins[0]
    hh = [L.piece_height("pawn"), 0.65 * L.piece_height("king")]
    need = RB.tilt_needed(kin, L, np.asarray(L.square_xy("e4"), float), hh)
    assert need <= 15.0, need
    del w
    gc.collect()
