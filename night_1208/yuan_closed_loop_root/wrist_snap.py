"""One wrist frame as the runner sees it (cameras only: no servo is touched), and what the two models find in it.
Run from the checkout under the arm lock:  wrist_snap.py OUT.jpg"""
import sys
import time

sys.path.insert(0, "ik_chess")
sys.path.insert(0, sys.argv[2])
from real import paths  # noqa: E402,F401
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from real.config import Config  # noqa: E402
from real.cameras import CvCamera, Undistort  # noqa: E402
from real.white_balance import load  # noqa: E402
from pathlib import Path  # noqa: E402

cfg = Config.load("calib/ik_real_long.json")
p = Path(cfg.intrinsics_dir) / "camera_intrinsics_wrist.json"
cam = CvCamera(cfg.cam_wrist, cfg.cam_size, undistort=Undistort(p) if p.exists() else None, view="wrist", colour=load(cfg))
time.sleep(2.0)
for _ in range(3):
    cam.latest()
    time.sleep(0.1)
img = cv2.cvtColor(cam.latest(), cv2.COLOR_RGB2BGR)
K = np.asarray(cam.undistort.newK, float) if cam.undistort is not None else None
cam.close()
cv2.imwrite(sys.argv[1], img)
print("frame", img.shape, "mean", round(float(img.mean()), 1), "burnt %", round(float((img.max(2) > 250).mean() * 100), 1), "K", None if K is None else np.round(K, 1).tolist())
from perceive import Perception  # noqa: E402
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", K, 0.02725, dev="cpu", yolo_base="yolo11s-pose.yaml")
per.warmup()
r = per.corners(img)
pts = r[0] if isinstance(r, tuple) else r
print("corners:", len(pts), "| ms", [round(x) for x in per.ms["corners"]])
kp, cls, conf = per.keypoints(img)
print("pieces:", len(cls), "".join(cls), "conf", np.round(conf, 2).tolist()[:20], "| ms", [round(x) for x in per.ms["piece"]])
v = img.copy()
for q in np.asarray(pts, float).reshape(-1, 2) * 2:
    cv2.circle(v, (int(q[0]), int(q[1])), 6, (0, 220, 0), 2, cv2.LINE_AA)
for (b, t), c in zip(kp, cls):
    cv2.line(v, (int(b[0]), int(b[1])), (int(t[0]), int(t[1])), (0, 200, 255), 2, cv2.LINE_AA)
    cv2.putText(v, c, (int(t[0]) + 4, int(t[1]) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2, cv2.LINE_AA)
cv2.imwrite(sys.argv[1].replace(".jpg", "_ann.jpg"), cv2.resize(v, None, fx=0.75, fy=0.75), [cv2.IMWRITE_JPEG_QUALITY, 80])
