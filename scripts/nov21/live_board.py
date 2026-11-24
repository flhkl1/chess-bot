"""Live C920 feed with the measured board drawn on: square outlines and names where the PLANNER puts them (Layout,
hinge gap included), rank 8 = the arm's side. Writes chess-bot/calib/photos/preview_board.jpg ~5 Hz.
Run with the ik-real .venv python."""
import json, os, sys, time
from pathlib import Path
import cv2, numpy as np

IK = Path.home() / "Desktop/chess/chess-bot-ik-real"
sys.path.insert(0, str(IK / "ik_chess")); sys.path.insert(0, str(IK / "src/robot"))
from real.config import Config  # noqa: E402
from real.boardlayout import layout_from_board_model  # noqa: E402
from board_geometry import Camera, load_board_model  # noqa: E402

OUT = Path.home() / "Desktop/chess/chess-bot/calib/photos/preview_board.jpg"
cfg = Config.load(IK / "calib/ik_real.json")
L = layout_from_board_model(load_board_model(IK / "calib/board_model.json"), cfg.robot_color, cfg.setup, cfg.arm)
cam = {c["name"]: Camera.from_dict(c) for c in json.load(open(IK / "calib/extrinsics_overhead.json"))}["overhead"]
z = L.board_top
names = [f + r for r in "12345678" for f in "abcdefgh"]
cen = {n: np.array([*L.square_xy(n), z]) * 1000.0 for n in names}      # mm (Camera works in mm)
half = L.square / 2 * 1000.0
R = np.array([[np.cos(np.radians(L.yaw_deg)), -np.sin(np.radians(L.yaw_deg))], [np.sin(np.radians(L.yaw_deg)), np.cos(np.radians(L.yaw_deg))]])
outlines = {}
for n, c in cen.items():
    pts = [np.array([*(c[:2] + R @ np.array(d) * half), z * 1000.0]) for d in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    outlines[n] = cam.project(np.array(pts)).astype(np.int32)
labels = {n: cam.project(c[None])[0] for n, c in cen.items()}
LAYF = Path("/tmp/claude-1000/-home-jack-Desktop-chess/949fab13-1fe7-47f9-9a7a-cd853c7e7ec8/scratchpad/measure_layout.json")
lay = json.load(open(LAYF)) if LAYF.exists() and "--measure" in sys.argv else {}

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
    for n, poly in outlines.items():
        cv2.polylines(f, [poly], True, (0, 200, 255), 1, cv2.LINE_AA)
    for n, p in labels.items():
        col = (60, 60, 255) if n[1] in "78" else ((255, 200, 60) if n[1] in "12" else (230, 230, 230))
        cv2.putText(f, n, (int(p[0]) - 11, int(p[1]) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(f, n, (int(p[0]) - 11, int(p[1]) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1, cv2.LINE_AA)
    for n, t in lay.items():
        cv2.polylines(f, [outlines[n]], True, (0, 255, 0), 3, cv2.LINE_AA)
        p = labels[n]
        cv2.putText(f, t.upper(), (int(p[0]) - 30, int(p[1]) - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(f, t.upper(), (int(p[0]) - 30, int(p[1]) - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
    msg = ("MEASURE: one WHITE piece on each green square, nothing else on the board, cable off the board" if lay
           else "Start position: BLACK on ranks 7-8 (red labels, arm side), WHITE on ranks 1-2 (blue)")
    cv2.putText(f, msg, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 0), 5)
    cv2.putText(f, msg, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
    cv2.imwrite(str(OUT) + ".tmp.jpg", f)
    os.replace(str(OUT) + ".tmp.jpg", OUT)
