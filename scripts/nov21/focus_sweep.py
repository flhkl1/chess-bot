"""C920: autofocus off, sweep fixed focus values, score ChArUco sharpness (Laplacian variance in the corner hull), keep the best."""
import sys, cv2, numpy as np
DEV = "/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0"
cap = cv2.VideoCapture(DEV, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
for _ in range(10): cap.read()
cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
board = cv2.aruco.CharucoBoard((7, 5), 0.030, 0.0225, d)
det = cv2.aruco.CharucoDetector(board)
res = []
for fv in [0, 10, 20, 30, 40, 50, 60, 75, 90]:
    cap.set(cv2.CAP_PROP_FOCUS, fv)
    for _ in range(15): ok, f = cap.read()
    g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
    cc, ci, _, _ = det.detectBoard(g)
    n = 0 if ci is None else len(ci)
    if n >= 4:
        x, y, w, h = cv2.boundingRect(cc.astype(np.float32))
        s = cv2.Laplacian(g[y:y+h, x:x+w], cv2.CV_64F).var()
    else:
        s = 0
    res.append((s, fv, n)); print(f"focus {fv:3d}  corners {n:2d}  sharp {s:7.1f}", flush=True)
best = max(res)
cap.set(cv2.CAP_PROP_FOCUS, best[1])
for _ in range(15): cap.read()
print("BEST focus", best[1], "AF now", cap.get(cv2.CAP_PROP_AUTOFOCUS), "focus now", cap.get(cv2.CAP_PROP_FOCUS))
cap.release()
