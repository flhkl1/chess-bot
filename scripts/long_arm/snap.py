"""One still from each fixed camera (overhead, diagonal), white-balanced and undistorted as the runs see them: <prefix>_overhead.jpg, ...
Run with the ik-real venv from the repo root, under the arm lock (scripts/long_arm/ik.sh holds it during real runs):
    flock -n ${XDG_RUNTIME_DIR:-/tmp}/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python scripts/long_arm/snap.py runs/snaps/now
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401
import cv2  # noqa: E402
from real.config import Config  # noqa: E402
from real.cameras import CvCamera  # noqa: E402
from real.white_balance import load  # noqa: E402

cfg = Config.load("calib/ik_real_long.json")
colour = load(cfg)
Path(sys.argv[1]).parent.mkdir(parents=True, exist_ok=True)
for v, src in (("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal)):
    c = CvCamera(src, cfg.cam_size, view=v, colour=colour)
    time.sleep(2.0)
    cv2.imwrite(f"{sys.argv[1]}_{v}.jpg", cv2.cvtColor(c.latest(), cv2.COLOR_RGB2BGR))
    c.close()
print("ok")
