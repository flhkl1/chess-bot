"""Live C920 feed with the touch targets drawn on (projected from the measured sheet pose, so a hand or the arm over
the sheet doesn't hide them), recorded corners in green, and the arm's FK tip as a magenta dot while touch_live runs.
Writes chess-bot/calib/photos/preview_touch.jpg about 5 times a second."""
import json, os, sys, time, csv
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, os.path.expanduser("~/Desktop/chess/chess-bot/src/robot"))
import calib_charuco as cc

S = Path(sys.argv[1])                     # scratchpad dir with ext2/poses_sheet.json
IK = Path.home() / "Desktop/chess/chess-bot-ik-real/calib"
OUT = Path.home() / "Desktop/chess/chess-bot/calib/photos/preview_touch.jpg"
SQ = 28.43
TARGETS = [0, 2, 5, 6, 9, 11, 12, 14, 17, 18, 21, 23]
j = json.load(open(Path.home() / "Desktop/chess/chess-bot/calib/camera_intrinsics_overhead.json"))
K = np.array([[j["fx"], 0, j["cx"]], [0, j["fy"], j["cy"]], [0, 0, 1.0]]); d = np.array(j["dist_coeffs"])
pose = json.load(open(S / "ext2/poses_sheet.json"))["overhead"]
R, t = np.array(pose["R"]), np.array(pose["t_mm"])
rv = cv2.Rodrigues(R)[0]
C = np.asarray(cc.make_board(SQ).getChessboardCorners(), float)
px = cv2.projectPoints(C, rv, t, K, d)[0].reshape(-1, 2)
T = np.array(json.load(open(IK / "sheet_estimate.json"))["T_robot_sheet"])
Ti = np.linalg.inv(T)

cap = cv2.VideoCapture("/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0", cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
last = 0
while True:
    ok, f = cap.read()
    if not ok:
        time.sleep(0.1); continue
    if time.time() - last < 0.2:
        continue
    last = time.time()
    done = set()
    try:
        for r in csv.DictReader(open(IK / "touches_live.csv")):
            done.add(int(r["label"]))
    except (OSError, KeyError, ValueError):
        pass
    for i, p in enumerate(px):
        c = tuple(int(v) for v in p)
        if i in TARGETS:
            col = (0, 200, 0) if i in done else (0, 230, 255)
            cv2.circle(f, c, 13, (0, 0, 0), 5); cv2.circle(f, c, 13, col, 3)
            cv2.putText(f, str(i), (c[0] + 12, c[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
            cv2.putText(f, str(i), (c[0] + 12, c[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
        else:
            cv2.circle(f, c, 3, (180, 180, 180), -1)
    msg = f"touch the YELLOW corners ({len(done & set(TARGETS))}/{len(TARGETS)} done, green = recorded)"
    try:
        tip = json.load(open(IK / "touches_live.csv.tip.json"))
        if time.time() - tip["t"] < 1.0:
            ps = Ti[:3, :3] @ np.array(tip["tip_mm"]) + Ti[:3, 3]
            q = cv2.projectPoints(ps.reshape(1, 3), rv, t, K, d)[0].ravel()
            cv2.drawMarker(f, (int(q[0]), int(q[1])), (255, 0, 255), cv2.MARKER_CROSS, 30, 3)
            msg += "   magenta + = where the arm thinks its tip is"
    except (OSError, ValueError, KeyError):
        pass
    cv2.putText(f, msg, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 5)
    cv2.putText(f, msg, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.imwrite(str(OUT) + ".tmp.jpg", f)
    os.replace(str(OUT) + ".tmp.jpg", OUT)
