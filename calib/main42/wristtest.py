"""Yuan's PiecePose v1 on wrist frames (the wrist aim's way: whole frame turned 180 deg), raw vs grey-world white balance."""
import sys, glob, numpy as np, cv2
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.piecepose import _paths
_paths()
from ultralytics import YOLO
m = YOLO("weights/piecepose-v1/pose_v1_mix.pt"); names = m.names
for f in sys.argv[1:]:
    bgr0 = cv2.imread(f)
    mean = bgr0.reshape(-1, 3).mean(0); wb = np.clip(bgr0.astype(np.float32) * (mean.mean() / mean), 0, 255).astype(np.uint8)
    for tag, im in (("raw", bgr0), ("wb", wb)):
        for imgsz in (1280, 960):
            r = m.predict(cv2.rotate(im, cv2.ROTATE_180), imgsz=imgsz, conf=0.05, iou=0.6, verbose=False, device="cpu", max_det=60)[0]
            h, w = im.shape[:2]
            dets = []
            if r.keypoints is not None and len(r.boxes):
                kp = np.array([w - 1, h - 1], float) - r.keypoints.xy.cpu().numpy()
                for k, c, s in zip(kp, r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
                    if s >= 0.1:
                        dets.append(f"{names[int(c)]} {s:.2f} base {np.round(k[0]).astype(int).tolist()} top {np.round(k[1]).astype(int).tolist()}")
            print(f"{f.split('/')[-1]} {tag:3s} imgsz {imgsz}: {len(dets)} dets  " + " | ".join(dets[:3]))
