"""Steady-state speed of the two wrist models on this machine.  fps.py CLOSED_LOOP_DIR IMG [cpu|cuda] [half]"""
import sys
import time

sys.path.insert(0, sys.argv[1])
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from perceive import Perception  # noqa: E402

dev = sys.argv[3] if len(sys.argv) > 3 else "cpu"
half = len(sys.argv) > 4
print(f"torch {torch.__version__}, device {dev}" + (f" ({torch.cuda.get_device_name(0)})" if dev == "cuda" else f" ({torch.get_num_threads()} threads)") + (", half precision" if half else ""))
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", np.eye(3), 0.042, dev=dev, yolo_base="yolo11s-pose.yaml", half=half)
per.warmup()
img = cv2.imread(sys.argv[2])


def t(fn, n=15):
    for _ in range(3):
        fn()
    if dev == "cuda":
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    for _ in range(n):
        fn()
    if dev == "cuda":
        torch.cuda.synchronize()
    return (time.perf_counter() - t0) / n * 1000


c = t(lambda: per.corners(img))
p2 = t(lambda: per.keypoints(img, imgsz=1280, rot180=True))
p1 = t(lambda: per.keypoints(img, imgsz=1280, rot180=False))
p960 = t(lambda: per.keypoints(img, imgsz=960, rot180=False))
p640 = t(lambda: per.keypoints(img, imgsz=640, rot180=False))
print(f"  corners (640x360 in, with the lattice search): {c:.0f} ms")
print(f"  pieces 1280 px with the 180-degree second pass (as the loop runs now): {p2:.0f} ms; single pass {p1:.0f} ms; 960 px {p960:.0f} ms; 640 px {p640:.0f} ms")
print(f"  one full look (corners + pieces as now): {c + p2:.0f} ms = {1000 / (c + p2):.1f} per second; corners + single-pass pieces: {c + p1:.0f} ms = {1000 / (c + p1):.1f} per second; "
      f"corners + 640 px pieces: {c + p640:.0f} ms = {1000 / (c + p640):.1f} per second")
