"""Board-model segmentation helpers of vision.py (issue #105)."""
import numpy as np

from ik_chess import vision


def test_board_plane_xy_matches_unproject():
    R = np.eye(3)                                                      # MuJoCo camera looks along its -z: with R = I it looks straight down
    t = np.array([0.1, 0.2, 0.3])
    size, fovy = (640, 360), 60.0
    xy, ok = vision.board_plane_xy(R, t, fovy, size, 0.0235)
    assert ok.all()
    for (u, v) in ((10, 20), (320, 180), (600, 300)):
        ref = vision.unproject_to_plane(np.array([u + 0.5, v + 0.5]), R, t, fovy, size, 0.0235)[:2]
        assert np.allclose(xy[v, u], ref, atol=1e-6)


def test_lab_is_neutral_for_grey():
    lab = vision._lab(np.full((2, 2, 3), 128, np.uint8))
    assert abs(lab[0, 0, 1]) < 1.0 and abs(lab[0, 0, 2]) < 1.0
