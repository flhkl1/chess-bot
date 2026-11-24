"""Plain live feed of one camera to chess-bot/calib/photos/preview_<name>.jpg (~5 Hz), with ChArUco corners marked
if visible. usage: python live_cam.py <name> <device>"""
import os, sys, time
from pathlib import Path
import cv2
sys.path.insert(0, os.path.expanduser("~/Desktop/chess/chess-bot/src/robot"))
import calib_charuco as cc

name, dev = sys.argv[1], sys.argv[2]
OUT = Path.home() / f"Desktop/chess/chess-bot/calib/photos/preview_{name}.jpg"
board = cc.make_board(28.43)
cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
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
    c, ids = cc.detect(f, board)
    if ids is not None and len(ids):
        cv2.aruco.drawDetectedCornersCharuco(f, c, ids, (0, 255, 0))
    cv2.imwrite(str(OUT) + ".tmp.jpg", cv2.resize(f, (960, 540)))
    os.replace(str(OUT) + ".tmp.jpg", OUT)
