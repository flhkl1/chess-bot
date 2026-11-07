"""Synthetic end-to-end checks for calibration.

1. ChArUco: render a printed ChArUco board into a distorted camera at random poses, recover K and dist.
2. Table plane: noisy touch points -> img->robot homography; then detect a moved chessboard and measure
   the error of all 64 square centres in robot coordinates (what the IK phases consume).
Run: python test_calib.py [--fk_noise_mm 1.5]
"""

import argparse
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, "..", "board"))
import calib_charuco
import detect
import synth
import table_calib


def test_charuco(rng, n=18):
    sq = 30.0
    board = calib_charuco.make_board(sq)
    tex = board.generateImage((calib_charuco.SQX * 100, calib_charuco.SQY * 100), marginSize=0)
    W, H = 640, 480
    K = np.array([[500, 0, 322], [0, 500, 238], [0, 0, 1.0]])
    dist = np.array([-0.28, 0.09, 0, 0, 0])
    w_mm, h_mm = calib_charuco.SQX * sq, calib_charuco.SQY * sq
    imgs = []
    # dense grid for distortion: map board mm -> distorted px via projectPoints, then remap
    for _ in range(n):
        rvec = rng.normal(0, 0.35, 3)
        tvec = np.array(
            [rng.uniform(-60, 60) - w_mm / 2, rng.uniform(-40, 40) - h_mm / 2, rng.uniform(380, 550)]
        )
        # build inverse map by sampling the board at texture resolution
        th, tw = tex.shape
        gy, gx = np.mgrid[0:th:2, 0:tw:2].astype(np.float64)
        obj = np.stack([gx / tw * w_mm, gy / th * h_mm, np.zeros_like(gx)], -1).reshape(-1, 3)
        px, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
        px = px.reshape(-1, 2)
        img = np.full((H, W), 128, np.uint8)
        ok = (px[:, 0] >= 0) & (px[:, 0] < W - 1) & (px[:, 1] >= 0) & (px[:, 1] < H - 1)
        # splat via a homography-free forward warp: use griddata-like nearest fill with a dilation
        u = np.round(px[ok]).astype(int)
        vals = tex[gy.reshape(-1)[ok].astype(int), gx.reshape(-1)[ok].astype(int)]
        img[u[:, 1], u[:, 0]] = vals
        img = cv2.medianBlur(img, 3)
        imgs.append(cv2.GaussianBlur(img, (0, 0), 0.6))
    res = calib_charuco.calibrate(imgs, board)
    Kh = np.array(res["K"])
    print(
        f"[charuco] {res['n_images']}/{n} images used, RMS {res['rms_px']:.3f}px | "
        f"f {Kh[0, 0]:.1f} (true 500), k1 {res['dist'][0]:.3f} (true -0.28), k2 {res['dist'][1]:.3f} (true 0.09)"
    )
    return res


def test_table(rng, fk_noise_mm, px_noise=0.4, n_points=8, trials=40):
    cam = synth.Camera()
    sq_mm = 35.0
    # robot base frame = table frame rotated 90 deg and offset (arm sits beside the board)
    a = np.deg2rad(90)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    off = np.array([250.0, -40.0])

    def to_robot(p):
        return p @ R.T + off

    # touch points spread over the table area
    pts_table = rng.uniform([-220, -180], [220, 180], (n_points, 2))
    uv = cam.project(np.hstack([pts_table, np.zeros((n_points, 1))])) + rng.normal(0, px_noise, (n_points, 2))
    xy = to_robot(pts_table) + rng.normal(0, fk_noise_mm, (n_points, 2))
    H_ir = table_calib.fit_img_to_robot(uv, xy)
    loo = table_calib.loo_error(uv, xy)
    errs, yaw_err, det_fail = [], [], 0
    for _ in range(trials):
        tx, ty = rng.uniform(-80, 80, 2)
        yaw = rng.uniform(-30, 30)
        img, g = synth.render(
            rng, cam=cam, sq_mm=sq_mm, tx=tx, ty=ty, yaw=yaw, occupancy=synth.start_occupancy()
        )
        d = detect.detect(img, H_prior=None)
        if (
            not d["ok"] or np.abs(d["corners"] - g["corners"]).max() > 3.0
        ):  # detector failure, reported separately
            det_fail += 1
            continue
        centers, yaw_hat, sq_hat = table_calib.square_centers_robot(table_calib.board_to_robot(d["H"], H_ir))
        gt_tab = synth.board_to_table(
            [[f + 0.5, r + 0.5] for r in range(8) for f in range(8)], sq_mm, tx, ty, yaw
        )[:, :2]
        gt = to_robot(gt_tab)
        pred = np.array(list(centers.values()))
        errs.append(np.linalg.norm(pred - gt, axis=1))
        yaw_err.append(abs(((yaw_hat - (yaw + 90)) + 180) % 360 - 180))
    e = np.concatenate(errs)
    print(
        f"[table] FK noise {fk_noise_mm}mm, {n_points} touch points: LOO median {np.median(loo):.2f}mm | "
        f"square-centre error over {len(errs)} moved boards: median {np.median(e):.2f}mm, p95 {np.percentile(e, 95):.2f}mm, "
        f"max {e.max():.2f}mm | yaw err median {np.median(yaw_err):.2f} deg | detector failures {det_fail}/{trials}"
    )
    return e


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--fk_noise_mm", type=float, default=1.5)
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    test_charuco(rng)
    for fk in (0.0, a.fk_noise_mm, 3.0):
        test_table(rng, fk)
