import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from real import handeye as H
from real import refine as R
from real.config import Config
from real.tests.test_boardlayout import make_model
from real.tests.test_handeye import true_mount
from real.twin import Twin


def test_locate_piece_recovers_offset():
    tw = Twin(Config(arm="stock"), make_model("black", cx=0, cy=238.0, yaw_files=180.0, z=23.5))
    L = tw.L
    sq = "e5"
    c = L.square_xy(sq)
    q5, e, *_ = tw.kin.solve([c[0], c[1] - 0.02, 0.12], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
    Tgc = true_mount()
    Tbc = R.camera_pose_base(tw.kin, q5, Tgc)
    K = np.array([[826.0, 0, 640], [0, 826.0, 360], [0, 0, 1]])
    img = np.full((720, 1280, 3), 120, np.uint8)
    # draw the square's lit colour and a piece disc displaced by (3, -4) mm
    true_xy = c + np.array([0.003, -0.004])
    hh = 0.04
    mid = np.array([*true_xy, L.board_top + 0.5 * hh])
    uv, z = R.project_points(Tbc, K, mid)
    rad_px = 0.012 * 826.0 / z[0]
    cv2.circle(img, (int(round(uv[0, 0])), int(round(uv[0, 1]))), int(rad_px), (20, 20, 20), -1)
    xy, info = R.locate_piece(img, Tbc, K, c, L.square, L.board_top, hh)
    assert xy is not None, info
    assert np.linalg.norm(xy - true_xy) < 0.0015, (xy - true_xy, info)


def test_rejects_empty_square_and_out_of_view():
    tw = Twin(Config(arm="stock"), make_model("black", cx=0, cy=238.0, yaw_files=180.0, z=23.5))
    c = tw.L.square_xy("e5")
    q5, *_ = tw.kin.solve([c[0], c[1], 0.12], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
    Tbc = R.camera_pose_base(tw.kin, q5, true_mount())
    K = np.array([[826.0, 0, 640], [0, 826.0, 360], [0, 0, 1]])
    img = np.full((720, 1280, 3), 120, np.uint8)
    xy, info = R.locate_piece(img, Tbc, K, c, tw.L.square, tw.L.board_top, 0.04)
    assert xy is None
    xy, info = R.locate_piece(img, Tbc, K, tw.L.square_xy("a1"), tw.L.square, tw.L.board_top, 0.04)
    assert xy is None
