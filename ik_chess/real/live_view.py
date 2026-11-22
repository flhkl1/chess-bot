"""Live view of the cameras for focusing: writes preview_<cam>.jpg for chess-bot/calib/photos/live.html (served at
http://127.0.0.1:8765/live.html?cam=wrist | overhead | side) about 5 times a second, with a sharpness score.

The score is the variance of the Laplacian in the centre of the frame (the box drawn): turn the focus until it peaks;
the best value so far is shown next to it. The overhead C920 focuses in software: type `f 45` + Enter here to set its
focus (it was calibrated at 40); `q` + Enter quits. Nothing moves the arm. When a run needs the cameras
(run.py, yolo_pieces.py, ...: camlock.py), this releases them, the run feeds the same previews while it works, and
this reopens them when the run exits.

NOTE: refocusing changes a camera's calibration (the focal length moves with the focus): after turning the wrist
lens, redo the wrist intrinsics and the self-driven hand-eye capture; the fixed cameras need their extrinsics redone.

  python ik_chess/real/live_view.py [--cams wrist,overhead,side]
"""
import argparse
import os
import select
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.config import Config  # noqa: E402
from real import white_balance as WB  # noqa: E402
from real import camlock  # noqa: E402

PREVIEW_DIR = camlock.PREVIEW_DIR
DEV = {"overhead": "cam_overhead", "side": "cam_diagonal", "wrist": "cam_wrist"}
COLOUR_VIEW = {"overhead": "overhead", "side": "diagonal"}


def sharpness(gray):
    h, w = gray.shape
    c = gray[h // 4: 3 * h // 4, w // 4: 3 * w // 4]
    return float(cv2.Laplacian(c, cv2.CV_64F).var())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--cams", default="wrist,overhead,side")
    ap.add_argument("--fps", type=float, default=5.0)
    a = ap.parse_args()
    cfg = Config.load(a.config)
    wb = WB.load(cfg)
    best = {name: 0.0 for name in a.cams.split(",")}

    def open_all(quiet=False):
        caps = {}
        for name in a.cams.split(","):
            path = getattr(cfg, DEV[name])
            real = Path(path).resolve() if str(path).startswith("/dev/") else None    # /dev/v4l/by-id/... -> /dev/videoN
            cap = None
            for dev in ([int(real.name[5:])] if real is not None and real.name[5:].isdigit() else []) + [path]:
                cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)  # the wrist camera opens by index, the C920 by name: try both
                if cap.isOpened():
                    break
            if not cap.isOpened():
                if not quiet:
                    print(f"{name}: cannot open {path} (in use by another program?)")
                continue
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.cam_size[0]); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.cam_size[1])
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if name in COLOUR_VIEW:
                WB.apply_controls(cap, COLOUR_VIEW[name], wb)
            if name == "overhead":
                cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            caps[name] = cap
            if not quiet:
                print(f"{name}: http://127.0.0.1:8765/live.html?cam={name}")
        return caps

    camlock.LIVE_PID.write_text(f"{os.getpid()}\n")
    caps = {} if camlock.run_holds_cameras() else open_all()
    if not caps and not camlock.run_holds_cameras():
        sys.exit("no camera opened")
    print("focus: watch the score; `f N` + Enter sets the overhead C920's focus; `q` + Enter quits")
    period = 1.0 / a.fps
    try:
        while True:
            t0 = time.time()
            if camlock.run_holds_cameras():               # a run needs the cameras: let go until it exits
                if caps:
                    for cap in caps.values():
                        cap.release()
                    caps = {}
                    camlock.PAUSED.write_text(f"{os.getpid()}\n")
                    print(time.strftime("%H:%M:%S"), "paused: a run is using the cameras")
                time.sleep(0.3)
                continue
            if not caps:                                   # the run is over: take them back (it may still be closing)
                if camlock.PAUSED.exists():
                    camlock.PAUSED.unlink()
                caps = open_all(quiet=True)
                if not caps:
                    time.sleep(1.0)
                    continue
                print(time.strftime("%H:%M:%S"), "resumed:", ", ".join(caps))
            if select.select([sys.stdin], [], [], 0)[0]:
                cmd = sys.stdin.readline().strip().split()
                if cmd and cmd[0] == "q":
                    break
                if len(cmd) == 2 and cmd[0] == "f" and "overhead" in caps:
                    caps["overhead"].set(cv2.CAP_PROP_FOCUS, float(cmd[1]))
                    best["overhead"] = 0.0
                    print(f"overhead focus -> {cmd[1]} (reads back {caps['overhead'].get(cv2.CAP_PROP_FOCUS):.0f})")
            for name, cap in caps.items():
                for _ in range(2):                         # drop a buffered frame: show what the lens sees now
                    cap.grab()
                ok, img = cap.retrieve()
                if not ok:
                    continue
                if name in COLOUR_VIEW:
                    img = WB.correct(img, COLOUR_VIEW[name], wb)
                s = sharpness(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
                best[name] = max(best[name], s)
                h, w = img.shape[:2]
                cv2.rectangle(img, (w // 4, h // 4), (3 * w // 4, 3 * h // 4), (0, 255, 255), 2)
                frac = s / max(best[name], 1e-9)
                cv2.rectangle(img, (20, 70), (20 + int(400 * frac), 95), (0, 255, 0) if frac > 0.95 else (0, 165, 255), -1)
                cv2.rectangle(img, (20, 70), (420, 95), (255, 255, 255), 2)
                txt = f"{name}  sharpness {s:6.0f}  best {best[name]:6.0f}"
                if name == "overhead":
                    txt += f"  focus {cap.get(cv2.CAP_PROP_FOCUS):.0f}"
                for col, th in (((0, 0, 0), 6), ((255, 255, 255), 2)):
                    cv2.putText(img, txt, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.1, col, th)
                tmp = PREVIEW_DIR / f"preview_{name}.tmp.jpg"
                cv2.imwrite(str(tmp), cv2.resize(img, (960, 540)))
                tmp.replace(PREVIEW_DIR / f"preview_{name}.jpg")
            time.sleep(max(0.0, period - (time.time() - t0)))
    finally:
        for cap in caps.values():
            cap.release()
        for f in (camlock.LIVE_PID, camlock.PAUSED):
            try:
                if f.exists() and f.read_text().split()[0] == str(os.getpid()):
                    f.unlink()
            except OSError:
                pass


if __name__ == "__main__":
    main()
