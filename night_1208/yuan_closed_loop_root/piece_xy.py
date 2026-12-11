"""Where does PiecePose put the piece on the board, and how tall is it? One hover frame + the board pose `check` measured on it.
piece_xy.py CLOSED_LOOP_DIR CHECK_JSON FRAME SQUARE"""
import json
import sys

sys.path.insert(0, sys.argv[1])
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from perceive import Perception, ray_plane  # noqa: E402

chk = json.load(open(sys.argv[2]))
K, s = np.array(chk["K"], float), chk["square_m"]
row = [r for r in chk["rows"] if r["square"] == sys.argv[4] and "T_B_cam_vision" in r][0]
T = np.array(row["T_B_cam_vision"], float)
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", K, s, dev="cpu", yolo_base="yolo11s-pose.yaml")
img = cv2.imread(sys.argv[3])
f, r = "abcdefgh".index(sys.argv[4][0]), int(sys.argv[4][1]) - 1
c = np.array([(f - 3.5) * s, (r - 3.5) * s])
print(f"{sys.argv[4]} centre in the board frame: {np.round(c * 1000, 1).tolist()} mm; TCP by vision {np.round(row['tcp_vision_mm'], 1).tolist()}")
Kinv = np.linalg.inv(K)
C = T[:3, 3]
for rot in (True, False):
    for conf in (0.25, 0.10):
        kp, names, cf = per.keypoints(img, imgsz=1280, conf=conf, rot180=rot)
        if not len(names):
            print(f"  rot180={rot} conf>={conf}: nothing")
            continue
        xy, lam = ray_plane(T, K, kp[:, 0])
        for i in np.argsort(-cf)[:4]:
            d = T[:3, :3] @ Kinv @ np.r_[kp[i, 1], 1.0]            # the top keypoint's ray in B
            # the point of the vertical line through the base nearest that ray
            A = np.c_[np.array([0, 0, 1.0]), -d]
            t, _ = np.linalg.lstsq(A, C - np.r_[xy[i], 0.0], rcond=None)[0]
            print(f"  rot180={rot} conf>={conf}: {names[i]} {cf[i]:.2f}; base on the board {np.round(xy[i] * 1000, 1).tolist()} mm = "
                  f"{np.round((xy[i] - c) * 1000, 1).tolist()} from the centre ({np.linalg.norm(xy[i] - c) / s:.2f} square); height by the top keypoint {t * 1000:.0f} mm")
