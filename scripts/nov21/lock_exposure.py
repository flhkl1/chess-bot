"""Switch each camera to manual exposure at its current auto value (and white balance to manual), so frames taken
minutes apart have the same brightness. UVC controls persist until the camera is unplugged or power-cycled.
usage: python lock_exposure.py [name ...]"""
import sys, time
import cv2, numpy as np

DEV = {"overhead": "/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0",
       "side": "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB2.0_CAM1_USB2.0_CAM1-video-index0",
       "wrist": "/dev/v4l/by-id/usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0"}
for name in (sys.argv[1:] or ["overhead", "side"]):
    cap = cv2.VideoCapture(DEV[name], cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")); cap.set(3, 1280); cap.set(4, 720)
    for _ in range(30): cap.read()                       # let auto exposure settle
    ae0, ex0, wb0 = cap.get(cv2.CAP_PROP_AUTO_EXPOSURE), cap.get(cv2.CAP_PROP_EXPOSURE), cap.get(cv2.CAP_PROP_AUTO_WB)
    b0 = np.mean([cap.read()[1].mean() for _ in range(5)])
    r1 = cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)          # V4L2: 1 = manual
    ae1 = cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)
    if ae1 != 1:
        r1 = cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)   # older OpenCV mapping
        ae1 = cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)
    cap.set(cv2.CAP_PROP_EXPOSURE, ex0)
    rw = cap.set(cv2.CAP_PROP_AUTO_WB, 0)
    for _ in range(10): cap.read()
    b1 = np.mean([cap.read()[1].mean() for _ in range(5)])
    print(f"{name}: auto-exposure {ae0} -> {ae1} (set ok {r1}), exposure {ex0} -> {cap.get(cv2.CAP_PROP_EXPOSURE)}, "
          f"auto-WB {wb0} -> {cap.get(cv2.CAP_PROP_AUTO_WB)} (set ok {rw}), brightness {b0:.1f} -> {b1:.1f}")
    cap.release()
