"""Grab one 1280x720 MJPG frame from each camera (by-id paths), report focus/AF state, save JPGs.
usage: python snap.py OUTDIR [cam ...]   cam in c920, sonix, wrist (default: all)"""
import sys, time, cv2
from pathlib import Path

CAMS = {
    "c920": "/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0",
    "sonix": "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB2.0_CAM1_USB2.0_CAM1-video-index0",
    "wrist": "/dev/v4l/by-id/usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0",
}
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
names = sys.argv[2:] or list(CAMS)
for n in names:
    cap = cv2.VideoCapture(CAMS[n], cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    ok = False
    for _ in range(20):
        ok, f = cap.read()
    af, fo = cap.get(cv2.CAP_PROP_AUTOFOCUS), cap.get(cv2.CAP_PROP_FOCUS)
    print(n, "ok" if ok else "FAIL", f.shape if ok else None, "autofocus", af, "focus", fo)
    if ok:
        cv2.imwrite(str(out / f"{n}.jpg"), f)
    cap.release()
