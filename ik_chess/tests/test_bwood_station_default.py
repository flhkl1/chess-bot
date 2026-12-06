"""B-wood station default (PR #315, user decision 2026-11-25): the carriage parks 170 mm toward -x of each board's centre; the FINAL layout has a 55 mm board in row 1 #0 and row 2 #0 trimmed 15 mm.
Layout checks are cheap; the world check builds one SimWorld (about 1 GB: run through dibs)."""
import copy
import gc
import importlib.util as u
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))      # reach_bwood imports simul_layouts from scripts/; without this the file fails when run alone (CI per-file runs)
SP = u.spec_from_file_location("reach_bwood", Path(__file__).resolve().parents[1] / "scripts" / "reach_bwood.py")
RB = u.module_from_spec(SP)
SP.loader.exec_module(RB)
rb = RB.rb


def test_every_bwood_board_layout_carries_the_off_centre_station():
    for bi in range(8):
        L, bd = rb.build(RB.J, bi)
        assert abs(L.station_dx + 0.170) < 1e-12, (bi, L.station_dx)


def test_other_layouts_keep_the_centre_station():
    from ik_chess.geometry import layout_for
    assert layout_for(0.057, "ext:140,150").station_dx == 0.0


@pytest.mark.parametrize("bi", [0, 3])
def test_the_world_parks_the_carriage_at_centre_minus_170_mm(bi):
    from ik_chess.motion import Skills
    w, L, bd = RB.make(bi)
    mo = Skills(w, 0, log=None)
    want = (bd["centre_x"] - 170.0) / 1000.0
    assert abs(mo.rail_station() - mo.rail_target(np.asarray(L.center, float)) - L.station_dx) < 1e-9, (mo.rail_station(), want)
    mo.station_dx = 0.0
    assert abs(mo.rail_station()) < 1e-9, "the explicit override still wins"
    del w, mo
    gc.collect()


def test_final_layout_board_swap_and_trim():
    J = RB.apply_final(copy.deepcopy(RB.J))
    base = {(b["row"], b["index"]): b for b in RB.J["boards"]}
    fin = {(b["row"], b["index"]): b for b in J["boards"]}
    assert fin[(1, 0)]["square_mm"] == 55 and base[(1, 0)]["square_mm"] == 60
    assert abs((fin[(1, 0)]["y_near"] - fin[(1, 0)]["y_far"]) - (8 * 55 + 50)) < 0.11, "a 55 mm board with 25 mm borders spans 490 mm"
    assert fin[(1, 0)]["y_near"] == base[(1, 0)]["y_near"], "the near edge stays against the beam"
    assert abs(fin[(2, 0)]["y_near"] - (base[(2, 0)]["y_near"] - 15)) < 1e-9 and abs(fin[(2, 0)]["y_far"] - (base[(2, 0)]["y_far"] - 15)) < 1e-9
    for k in set(base) - {(1, 0), (2, 0)}:
        assert fin[k] == base[k], k
    # the playing area of row 2 #0 sits 15 mm nearer the rail
    L0, _ = rb.build(RB.J, 4)
    L1, _ = rb.build(J, 4)
    d = np.asarray(L0.square_xy("h8"), float) - np.asarray(L1.square_xy("h8"), float)
    assert abs(np.linalg.norm(d) - 0.015) < 1e-9, d
