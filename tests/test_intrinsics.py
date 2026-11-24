"""ChArUco calibration -> Kripner's intrinsics JSON -> his Undistorter straightens the lens."""

import json
import os
import sys
from pathlib import Path

import cv2
import pytest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot"), str(ROOT / "src" / "board"),
                os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))]
if not Path(os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))).exists():
    pytest.skip("needs Kripner's vla-chess (third_party/vla-chess or $VLA_CHESS), which is not vendored in this repo", allow_module_level=True)
import calib_charuco  # noqa: E402

K_TRUE = np.array([[500, 0, 322], [0, 500, 238], [0, 0, 1.0]])
D_TRUE = np.array([-0.28, 0.09, 0, 0, 0])
SQ = 30.0


def render(rvec, tvec, W=640, H=480):
    """The printed board seen through a distorted lens (same splatting as src/robot/test_calib.py)."""
    board = calib_charuco.make_board(SQ)
    tex = board.generateImage((calib_charuco.SQX * 100, calib_charuco.SQY * 100), marginSize=0)
    w_mm, h_mm = calib_charuco.SQX * SQ, calib_charuco.SQY * SQ
    th, tw = tex.shape
    gy, gx = np.mgrid[0:th:2, 0:tw:2].astype(np.float64)
    obj = np.stack([gx / tw * w_mm, gy / th * h_mm, np.zeros_like(gx)], -1).reshape(-1, 3)
    px = cv2.projectPoints(obj, rvec, tvec, K_TRUE, D_TRUE)[0].reshape(-1, 2)
    img = np.full((H, W), 128, np.uint8)
    ok = (px[:, 0] >= 0) & (px[:, 0] < W - 1) & (px[:, 1] >= 0) & (px[:, 1] < H - 1)
    u = np.round(px[ok]).astype(int)
    img[u[:, 1], u[:, 0]] = tex[gy.reshape(-1)[ok].astype(int), gx.reshape(-1)[ok].astype(int)]
    return cv2.GaussianBlur(cv2.medianBlur(img, 3), (0, 0), 0.6)


def homography_rms(img, board):
    """A flat board seen by a pinhole camera is exactly a homography; lens distortion breaks that."""
    c, ids = calib_charuco.detect(img, board)
    assert ids is not None and len(ids) >= 12
    obj = board.getChessboardCorners()[ids.ravel(), :2].astype(np.float32)
    H, _ = cv2.findHomography(obj, c.reshape(-1, 2), 0)
    pred = cv2.perspectiveTransform(obj[None], H)[0]
    return float(np.sqrt(np.mean(np.sum((pred - c.reshape(-1, 2)) ** 2, axis=1))))


def corner_error_vs_sim_camera(img, board, rv, tv):
    """RMS px between the detected corners and where the sim's ideal pinhole camera puts them."""
    from model import CAM_HFOV

    f = 320 / np.tan(np.radians(CAM_HFOV / 2))
    k_sim = np.array([[f, 0, 320], [0, f, 240], [0, 0, 1.0]])
    c, ids = calib_charuco.detect(img, board)
    assert ids is not None and len(ids) >= 12
    obj = board.getChessboardCorners()[ids.ravel()].astype(np.float64)
    ideal = cv2.projectPoints(obj, rv, tv, k_sim, None)[0].reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((c.reshape(-1, 2) - ideal) ** 2, axis=1))))


W_MM, H_MM = calib_charuco.SQX * SQ, calib_charuco.SQY * SQ
EDGE_VIEW = (np.array([0.2, -0.3, 0.1]), np.array([-W_MM / 2 - 90, -H_MM / 2, 260.0]))  # off-centre, tilted


def test_kripner_json_drives_his_undistorter_to_the_sim_camera(tmp_path):
    """Our JSON + his Undistorter = the sim's pinhole, to detection precision (exact lens given)."""
    from camera.undistort import Undistorter

    res = {"K": K_TRUE.tolist(), "dist": list(D_TRUE), "image_size": (640, 480), "n_images": 20, "rms_px": 0.3}
    path = tmp_path / "camera_intrinsics_overhead.json"
    path.write_text(json.dumps(calib_charuco.kripner_json(res, "overhead")))
    board = calib_charuco.make_board(SQ)
    img = render(*EDGE_VIEW)
    raw = corner_error_vs_sim_camera(img, board, *EDGE_VIEW)
    fixed = corner_error_vs_sim_camera(Undistorter("overhead", path=str(path))(img), board, *EDGE_VIEW)
    assert raw > 10 and fixed < 0.7, (raw, fixed)


def test_calibration_from_photos_recovers_the_lens():
    """Photos that reach every part of the frame (as the README asks) pin the lens down."""
    rng = np.random.default_rng(0)
    imgs = [render(rng.normal(0, 0.3, 3), np.array([rng.uniform(-170, 170) - W_MM / 2,
                                                    rng.uniform(-110, 110) - H_MM / 2, rng.uniform(260, 520)]))
            for _ in range(30)]
    res = calib_charuco.calibrate(imgs, calib_charuco.make_board(SQ))
    js = calib_charuco.kripner_json(res, "wrist")
    assert res["rms_px"] < 1.0
    assert abs(js["fx"] - 500) < 5 and abs(js["fy"] - 500) < 5
    assert abs(js["cx"] - 322) < 10 and abs(js["cy"] - 238) < 10
    assert abs(js["dist_coeffs"][0] + 0.28) < 0.02
