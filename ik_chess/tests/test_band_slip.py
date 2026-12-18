"""The slip metric of simtest/band.py is measured in the gripper frame: a rigidly held, off-centre piece does not 'slip' when the wrist turns. Pure Python."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest.band import held_offset, in_grasp_rotation_deg, in_grasp_spin_deg, slip_rate_mm_s  # noqa: E402


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def test_a_rigidly_held_off_centre_piece_has_zero_slip_when_the_wrist_turns():
    local = np.array([0.006, 0.0, -0.02])          # piece 6 mm off the TCP axis, in the gripper frame
    tcp = np.array([0.1, 0.2, 0.05])
    offs = [held_offset(tcp + _rz(a) @ local, tcp, _rz(a)) for a in (0.0, 0.7, 1.9)]
    assert max(np.linalg.norm(o - offs[0]) for o in offs) < 1e-12
    world = [(tcp + _rz(a) @ local) - tcp for a in (0.0, 1.9)]
    assert np.linalg.norm(world[1] - world[0]) > 0.008          # the world-frame metric would have reported about 12 mm


def test_a_piece_that_moves_in_the_jaws_is_slip():
    R, tcp = _rz(0.3), np.zeros(3)
    a = held_offset(np.array([0.004, 0, 0]), tcp, R)
    b = held_offset(np.array([0.004, 0.003, 0]), tcp, R)
    assert abs(np.linalg.norm(b - a) - 0.003) < 1e-12


def test_slip_rate_is_the_growth_in_the_last_quarter():
    flat = [3.0] * 40
    growing = [0.1 * i for i in range(40)]          # 0.1 mm per tick at dt 0.01 -> 10 mm/s
    assert slip_rate_mm_s(flat, 0.01) == 0.0
    assert abs(slip_rate_mm_s(growing, 0.01) - 10.0) < 1e-6
    assert slip_rate_mm_s([1.0, 2.0], 0.01) == 0.0 and slip_rate_mm_s([5.0] * 20 + [1.0] * 20, 0.01) == 0.0


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def test_a_piece_held_at_a_tilted_approach_has_zero_in_grasp_rotation_but_world_tilt():
    Rg = _rx(np.radians(15))                      # gripper tilted 15 deg: the planner's approach tilt
    Rp = Rg.copy()                                # piece rigid in the jaws: leans 15 deg from world vertical
    ax0 = Rg.T @ Rp[:, 2]
    assert abs(np.degrees(np.arccos(Rp[2, 2])) - 15) < 1e-9
    assert in_grasp_rotation_deg(Rp, Rg, ax0) < 1e-6
    Rg2 = _rz(1.2) @ _rx(np.radians(40))          # the wrist turns and tilts further; piece still rigid
    assert in_grasp_rotation_deg(Rg2 @ Rg.T @ Rp, Rg2, ax0) < 1e-6


def test_a_piece_that_rotates_in_the_jaws_is_measured():
    Rg = np.eye(3)
    ax0 = Rg.T @ np.eye(3)[:, 2]
    assert abs(in_grasp_rotation_deg(_rx(np.radians(7)), Rg, ax0) - 7.0) < 1e-9


def test_spin_about_the_pieces_own_axis_is_not_tilt_and_tilt_is_not_spin():
    Rg = _rx(np.radians(15))
    Rp0 = Rg.copy()
    rel0 = Rg.T @ Rp0
    ax0 = Rg.T @ Rp0[:, 2]
    spun = Rp0 @ _rz(np.radians(40))               # turn the piece 40 deg about its own vertical axis in the jaws
    assert in_grasp_rotation_deg(spun, Rg, ax0) < 1e-6                     # the tilt measure (what gates) does not see it
    assert abs(in_grasp_spin_deg(spun, Rg, rel0) - 40.0) < 1e-6
    tipped = Rp0 @ _rx(np.radians(12))             # tip it 12 deg
    assert abs(in_grasp_rotation_deg(tipped, Rg, ax0) - 12.0) < 1e-6 and in_grasp_spin_deg(tipped, Rg, rel0) < 1e-6
