"""The bare table beside a tilted board (2026-12-04, long arm): with `table_level` the table is level in the REAL (arm) frame, not parallel to the board
plane the twin's scene is rotated to. A touch-off found no table above 2.75 mm at (-287, 389), where the board-parallel table stood at 8.2 mm."""
import numpy as np

from ik_chess.geometry import Layout

# the long rig's measured board plane (calib/board_model_long.json, 2026-12-03): 1.4 deg
R = (0.9997920525573926, -0.00013011657282320057, -0.020392025714809192, -0.00013011657282320057, 0.9999185836463725, -0.012759668816618623,
     0.020392025714809192, 0.012759668816618623, 0.9997106362037651)
C = (0.011171558747112922, 0.4120514886793735, 0.018557740431997344)


def _real_z(L, xy, z):
    Rm = np.asarray(L.scene_tilt, float).reshape(3, 3)
    c = np.asarray(L.tilt_center, float)
    return float((c + Rm.T @ (np.array([xy[0], xy[1], z]) - c))[2])


def test_level_table_is_level_in_the_real_frame():
    L = Layout(table_top=0.0018, table_level=True, scene_tilt=R, tilt_center=C)
    for xy in [(-0.287, 0.389), (0.18, 0.48), (0.29, 0.30), (-0.25, 0.56)]:
        assert not L.on_slab(np.array(xy))
        assert abs(_real_z(L, xy, L.top_at(np.array(xy))) - 0.0018) < 1e-6
    # at the left-hand table spot the scene height drops by the 6.4 mm the board-parallel table was off
    assert abs(L.top_at(np.array((-0.287, 0.389))) - (-0.0046)) < 0.0003


def test_without_table_level_the_table_follows_the_scene():
    L = Layout(table_top=0.0018, scene_tilt=R, tilt_center=C)
    assert L.top_at(np.array((-0.287, 0.389))) == 0.0018
    assert np.allclose(L.table_normal(), [0, 0, 1])


def test_tray_slots_stand_on_the_level_table():
    L = Layout(table_top=0.0018, table_level=True, scene_tilt=R, tilt_center=C)
    for s in L.tray_slots(0):
        assert abs(_real_z(L, s[:2], s[2]) - 0.0018) < 1e-6
