"""Live aiming view for a fixed camera (docs/CALIBRATION.md: a camera moved). Shows the camera's picture with the board the
lattice finder sees (the same camera-pose-free finder as the board-state service): a GREEN outline = found, aim done when it is
centred with a margin all round; RED = not found. Auto exposure ON while aiming (the picture is for a person); the calibration's
colour stage sets the locked exposure and white balance afterwards.

  python scripts/long_arm/aim_cam.py overhead|diagonal        q or Esc in the window = quit
Run it only while no calibration or game holds the camera."""
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

cv2.ocl.setUseOpenCL(False)
sys.path.insert(0, str(Path.home() / "Desktop/chess/run_logs/board_state"))
import board_state as BS  # noqa: E402

DEV = {"overhead": "/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0",
       "diagonal": "/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0"}
view = sys.argv[1] if len(sys.argv) > 1 else "overhead"
dev = DEV[view]
subprocess.run(["v4l2-ctl", "-d", dev, "-c", "auto_exposure=3,white_balance_automatic=1"], capture_output=True)
cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
win = f"AIM {view} camera: whole board inside, green = found (q = quit)"
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
cv2.resizeWindow(win, 1120, 630)
last, C, why = 0.0, None, "looking..."
out = Path.home() / "Desktop/chess/run_logs/calib" / f"aim_{view}.jpg"      # what the window shows, for an agent watching
out.parent.mkdir(parents=True, exist_ok=True)
said, saved = None, 0.0
while True:
    ok, img = cap.read()
    if not ok:
        time.sleep(0.05)
        continue
    if time.time() - last > 0.7:                      # the finder takes ~0.2-0.5 s: a few times a second is plenty
        last = time.time()
        try:
            Hs, C = BS.grids(img)
            why = "" if Hs is not None else str(C)
            if Hs is None:
                C = None
        except Exception as e:                        # noqa: BLE001  (blank / dark frames)
            C, why = None, f"finder failed ({type(e).__name__})"
    vis = img.copy()
    h, w = vis.shape[:2]
    cv2.line(vis, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
    cv2.line(vis, (0, h // 2), (w, h // 2), (255, 255, 255), 1)
    if C is not None:
        pts = np.round(np.asarray(C, float)).astype(np.int32)
        cv2.polylines(vis, [pts], True, (0, 255, 0), 4)
        cx, cy = pts.mean(0)
        margin = min(pts[:, 0].min(), w - pts[:, 0].max(), pts[:, 1].min(), h - pts[:, 1].max())
        msg = f"BOARD FOUND  centre off by ({cx - w / 2:+.0f}, {cy - h / 2:+.0f}) px, margin {margin} px"
        col = (0, 255, 0) if margin > 40 else (0, 200, 255)
    else:
        msg, col = f"NO BOARD: {why[:70]}", (0, 0, 255)
    cv2.rectangle(vis, (0, 0), (w, 54), (0, 0, 0), -1)
    cv2.putText(vis, msg, (14, 38), cv2.FONT_HERSHEY_SIMPLEX, 1.1, col, 3)
    cv2.imshow(win, vis)
    state = msg.split("  ")[0] if C is not None else "NO BOARD"
    if state != said or time.time() - saved > 5:
        if state != said:
            print(time.strftime("%H:%M:%S"), msg, flush=True)
        said, saved = state, time.time()
        cv2.imwrite(str(out), cv2.resize(vis, (640, 360)))
    k = cv2.waitKey(30) & 0xFF
    if k in (ord("q"), 27):
        break
cap.release()
cv2.destroyAllWindows()
