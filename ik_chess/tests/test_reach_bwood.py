"""The B-wood reach study (scripts/reach_bwood.py, PR #315) is reproducible from the repo: the station of each board is its centre x, and a centre square is reachable from the station within 15 degrees.
Run from ik_chess/ through dibs (one world, about 1 GB)."""
import gc
import importlib.util as u
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))  # reach_bwood imports simul_layouts from scripts/; without this the file fails at collection when run alone (#572)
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


def test_layout_file_and_mount_code_agree_on_the_base_yaw():
    """layout_Bwood_lean.json gives carriage.base_yaw_deg = -2.5 RELATIVE TO THE RAIL (0 = the arm points along the rail; docs/SIMUL_RAIL.md 3f: pan +92.5 for row 2 and -87.5 for row 1, 'base yaw -2.5
    balances the range'). rail_bwood.py mounts the base in the Layout convention (0 = +Y, across the rails): -90 (along +x) plus -2.5 = -92.5. They are the SAME mount, not a conflict: this test keeps them so."""
    L, bd = RB.rb.build(RB.J, 0)
    assert abs(L.robots[0][2] - (-90.0 + RB.J["carriage"]["base_yaw_deg"])) < 1e-9, (L.robots[0][2], RB.J["carriage"]["base_yaw_deg"])
    fwd = np.array([-np.sin(np.deg2rad(L.robots[0][2])), np.cos(np.deg2rad(L.robots[0][2]))])
    assert fwd[0] > 0.99, fwd                                       # the arm points along the rail (+x), boards on both sides
