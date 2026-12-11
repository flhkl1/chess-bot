"""One still from every camera of the config as the runs see them (white-balanced, undistorted). Cameras only: no servo is touched.
Run from the checkout under the arm lock:  cams_snap.py OUT_PREFIX"""
import sys
import time
from pathlib import Path

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401
import cv2  # noqa: E402
from real.config import Config  # noqa: E402
from real.cameras import CvCamera, Undistort  # noqa: E402
from real.white_balance import load  # noqa: E402

cfg = Config.load("calib/ik_real_long.json")
colour = load(cfg)
for v, src in (("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal), ("wrist", cfg.cam_wrist)):
    if src is None:
        print(v, "not in the config (null)")
        continue
    try:
        p = Path(cfg.intrinsics_dir) / f"camera_intrinsics_{v}.json"
        c = CvCamera(src, cfg.cam_size, undistort=Undistort(p) if p.exists() else None, view=v, colour=colour)
        time.sleep(2.0)
        for _ in range(3):
            c.latest()
            time.sleep(0.1)
        img = cv2.cvtColor(c.latest(), cv2.COLOR_RGB2BGR)
        c.close()
        cv2.imwrite(f"{sys.argv[1]}_{v}.jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        print(v, "ok", img.shape, "mean", round(float(img.mean()), 1), "undistorted" if p.exists() else "raw (no intrinsics file)")
    except Exception as e:  # noqa: BLE001
        print(v, "FAILED:", e)
