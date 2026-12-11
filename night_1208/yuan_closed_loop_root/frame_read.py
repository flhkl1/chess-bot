"""What the two models find in a saved wrist frame (no camera, no arm):  frame_read.py CLOSED_LOOP_DIR IMG [IMG ...]"""
import json
import sys

sys.path.insert(0, sys.argv[1])
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from perceive import Perception  # noqa: E402

K = np.array(json.load(open("calib/camera_intrinsics_wrist.json"))["K"], float)
sq = json.load(open("calib/board_model_long.json"))["square_mm"] / 1000
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", K, sq, dev="cpu", yolo_base="yolo11s-pose.yaml")
per.warmup()
for f in sys.argv[2:]:
    img = cv2.imread(f)
    half, det, lat = per.corners(img)
    kp, cls, conf = per.keypoints(img)
    print(f"{f.split('/')[-1]}: {img.shape[1]}x{img.shape[0]}, corners {len(det)}, lattice ok {lat.get('ok')} n {lat.get('n')}; pieces {len(cls)} "
          f"{''.join(cls)} conf {np.round(conf, 2).tolist()[:16]}")
    v = img.copy()
    for q in np.asarray(det, float)[:, :2] * 2:
        cv2.circle(v, (int(q[0]), int(q[1])), 7, (0, 220, 0), 2, cv2.LINE_AA)
    for (b, t), c in zip(kp, cls):
        cv2.line(v, (int(b[0]), int(b[1])), (int(t[0]), int(t[1])), (0, 200, 255), 3, cv2.LINE_AA)
        cv2.putText(v, c, (int(t[0]) + 4, int(t[1]) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2, cv2.LINE_AA)
    cv2.imwrite(sys.argv[1] + "/../../out/snaps/read_" + f.split("/")[-1], cv2.resize(v, None, fx=0.75, fy=0.75), [cv2.IMWRITE_JPEG_QUALITY, 78])
