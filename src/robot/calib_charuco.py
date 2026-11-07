"""Camera intrinsics + lens distortion from ChArUco photos.

Print the board:  python calib_charuco.py make_board --out charuco.png   (print it flat, measure a square)
Take 15-25 photos with each camera: board tilted at different angles, covering the corners of the frame.
Calibrate:        python calib_charuco.py calibrate "photos/overhead/*.jpg" --square_mm 30 --out overhead.json
Undistort before board detection and the table calibration if RMS distortion is noticeable (wide USB cams).
"""

import argparse
import glob
import json
from pathlib import Path

import cv2
import numpy as np

DICT = cv2.aruco.DICT_5X5_100
SQX, SQY = 7, 5  # squares
MARKER_FRAC = 0.75  # marker size / square size


def make_board(square_mm=30.0):
    d = cv2.aruco.getPredefinedDictionary(DICT)
    return cv2.aruco.CharucoBoard((SQX, SQY), square_mm, square_mm * MARKER_FRAC, d)


def detect(img, board):
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    det = cv2.aruco.CharucoDetector(board)
    ch_corners, ch_ids, _, _ = det.detectBoard(gray)
    return ch_corners, ch_ids


def calibrate(images, board, min_corners=8):
    objs, imgs, size, used = [], [], None, []
    for path_or_img in images:
        img = cv2.imread(path_or_img) if isinstance(path_or_img, str) else path_or_img
        size = img.shape[1::-1]
        c, ids = detect(img, board)
        if ids is None or len(ids) < min_corners:
            continue
        o, i = board.matchImagePoints(c, ids)
        objs.append(o)
        imgs.append(i)
        used.append(path_or_img if isinstance(path_or_img, str) else len(used))
    if len(objs) < 5:
        raise RuntimeError(f"only {len(objs)} usable images; need >= 5 (aim for 15+)")
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objs, imgs, size, None, None)
    return {
        "rms_px": float(rms),
        "K": K.tolist(),
        "dist": dist.ravel().tolist(),
        "image_size": list(size),
        "n_images": len(objs),
    }


def undistort(img, calib):
    K = np.array(calib["K"])
    d = np.array(calib["dist"])
    return cv2.undistort(img, K, d)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    m = sub.add_parser("make_board")
    m.add_argument("--out", default="charuco.png")
    c = sub.add_parser("calibrate")
    c.add_argument("glob")
    c.add_argument("--square_mm", type=float, required=True)
    c.add_argument("--out", default="camera.json")
    a = ap.parse_args()
    if a.cmd == "make_board":
        b = make_board()
        img = b.generateImage((SQX * 300, SQY * 300), marginSize=60)
        cv2.imwrite(a.out, img)
        print("wrote", a.out, "- print at 100% scale and measure one square")
    else:
        res = calibrate(sorted(glob.glob(a.glob)), make_board(a.square_mm))
        Path(a.out).write_text(json.dumps(res, indent=1))
        print(f"RMS reprojection {res['rms_px']:.3f}px from {res['n_images']} images -> {a.out}")
