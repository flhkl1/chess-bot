"""Offline: the patched wrist aim's white balance + dedupe on saved wrist frames (the wrist aim's own model call)."""
import sys, numpy as np, cv2
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.piecepose import _paths
_paths()
from ultralytics import YOLO
from real.match import wrist_aim as W
m = YOLO("weights/piecepose-v1/pose_v1_mix.pt")
for f in sys.argv[1:]:
    rgb = cv2.imread(f)[..., ::-1]
    bgr = W.wb_grey(cv2.rotate(np.ascontiguousarray(rgb[..., ::-1]), cv2.ROTATE_180))
    r = m.predict(bgr, imgsz=1280, conf=W.CONF, iou=0.6, verbose=False, device="cpu", max_det=60)[0]
    h, w = rgb.shape[:2]
    kp = np.array([w - 1, h - 1], float) - r.keypoints.xy.cpu().numpy()
    k2, n2, c2 = W.dedupe(kp, [m.names[int(c)] for c in r.boxes.cls.cpu().numpy()], r.boxes.conf.cpu().numpy())
    print(f.split("/")[-1], "raw", len(kp), "-> after dedupe", len(n2), [(n, round(float(c), 2), np.round(k[0]).astype(int).tolist()) for n, c, k in zip(n2, c2, k2)])
