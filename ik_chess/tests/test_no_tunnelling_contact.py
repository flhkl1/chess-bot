"""#261: `no_tunnelling` measures the TRUE lowest point of the piece's collision geometry (MuJoCo's contact distances are a cross-check), not the axis-aligned bound of its geoms. The bound overstates a tilted ROUND base: a base disc tilted
by t about a diagonal axis has its lowest rim point at r sin(t) below the centre, but the axis-aligned box of the geom reaches sqrt(2) r sin(t). Same thresholds (1 mm into the board, 0.5 mm into the floor)."""
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest.trace import piece_margins, piece_margins_aabb, piece_penetration  # noqa: E402

R_BASE, HH, TILT = 0.011, 0.002, np.radians(17.0)
XML = f"""<mujoco><worldbody>
<geom name="board_slab" type="box" size="0.1 0.1 0.01" pos="0 0 -0.01"/>
<body name="w_N_0" pos="0 0 0.05"><freejoint/><geom name="base" type="cylinder" size="{R_BASE} {HH}" mass="0.01"/></body>
</worldbody></mujoco>"""


def _world(press_mm):
    """A tilted base disc (17 deg about the diagonal axis) whose lowest rim point is `press_mm` below the board top."""
    m = mujoco.MjModel.from_xml_string(XML)
    d = mujoco.MjData(m)
    ax = np.array([1.0, 1.0, 0.0]) / np.sqrt(2)
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, ax, TILT)
    z_true_low = R_BASE * np.sin(TILT) + HH * np.cos(TILT)          # lowest rim point below the centre
    d.qpos[:3] = [0.0, 0.0, -press_mm / 1000 + z_true_low]
    d.qpos[3:7] = q
    mujoco.mj_forward(m, d)
    bid = {"w_N_0": int(m.body("w_N_0").id)}
    L = SimpleNamespace(center=(0.0, 0.0), square=0.057, board_top=0.0, square_of_xy=lambda xy: "f3")
    return SimpleNamespace(m=m, d=d, bid=bid, names=["w_N_0"], L=L, pos=lambda n: d.qpos[:3].copy())


def test_the_contact_cross_check_agrees_with_the_true_rim_depth():
    w = _world(0.05)
    pen = piece_penetration(w)["w_N_0"]["surface"]
    assert abs(pen - 0.05) < 0.03, pen


def test_the_axis_aligned_bound_overstates_a_tilted_round_base_and_the_contact_measure_does_not():
    w = _world(0.05)                                        # pressed 0.05 mm: well inside the 1 mm allowance
    assert piece_margins_aabb(w)[0][0] < 0.0, "the old bound should flag this (it reads about -0.4 mm of margin)"
    assert piece_margins(w)[0][0] > 0.0, piece_margins(w)          # (0.5 = the floor allowance with no floor contact; the board margin is 0.95)


def test_a_real_penetration_beyond_the_allowance_is_still_flagged():
    w = _world(2.0)                                         # 2 mm into the board: above the 1 mm allowance
    assert piece_margins(w)[0][0] < 0.0, piece_margins(w)


def _world_below_board():
    """The same tilted base disc, but entirely UNDER the board slab (4 cm below the board top): no contact with anything, so a contact-only measure cannot see it."""
    w = _world(0.05)
    w.d.qpos[2] = -0.04
    mujoco.mj_forward(w.m, w.d)
    return w


def test_a_piece_that_went_fully_through_the_board_with_no_contact_is_still_flagged():
    w = _world_below_board()
    assert "w_N_0" not in piece_penetration(w), "setup: the piece must touch no board geom"
    assert piece_margins(w)[0][0] < 0.0, piece_margins(w)


def test_the_true_lowest_point_of_the_tilted_disc_is_its_rim_not_the_bounding_box_corner():
    from simtest.trace import true_lowest_z
    w = _world(0.05)
    assert abs(true_lowest_z(w, "w_N_0") - (-0.00005)) < 2e-6, true_lowest_z(w, "w_N_0")
