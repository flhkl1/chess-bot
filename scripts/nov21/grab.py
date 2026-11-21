"""Grab averaged frames from the fixed cameras with exposure and white balance SET EXPLICITLY on every open (the C920
does not keep its manual exposure value across opens). usage: python grab.py OUTDIR"""
import sys, os
import cv2, numpy as np

SET = {"overhead": ("/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0", 156),
       "diagonal": ("/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB2.0_CAM1_USB2.0_CAM1-video-index0", 300)}
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
for n, (d, ex) in SET.items():
    cap = cv2.VideoCapture(d, cv2.CAP_V4L2); cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(3, 1280); cap.set(4, 720)
    for _ in range(3): cap.read()
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1); cap.set(cv2.CAP_PROP_EXPOSURE, ex); cap.set(cv2.CAP_PROP_AUTO_WB, 0)
    for _ in range(20): cap.read()
    got = cap.get(cv2.CAP_PROP_EXPOSURE)
    fr = [cap.read()[1].astype(np.float32) for _ in range(8)]
    img = np.mean(fr, 0).round().astype(np.uint8)
    cv2.imwrite(f"{out}/{n}.jpg", img)
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    print(f"{n}: exposure set {ex}, read back {got}, auto {cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)}, mean {g.mean():.1f},"
          f" saturated {(g >= 250).mean() * 100:.2f} %")
    cap.release()
