"""Mean undistorted frames (K = newK, as in calib/extrinsics_long.json) from the overhead and side cameras: grab2.py OUT_PREFIX"""
import sys, time, numpy as np, cv2
from pathlib import Path
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.cameras import CvCamera, Undistort
cfg = Config.load("calib/ik_real_long.json")
for view, src in (("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal)):
    und = Undistort(Path("calib") / f"camera_intrinsics_{view}.json")
    c = CvCamera(src, cfg.cam_size, undistort=und, view=view); time.sleep(1.5)
    fr = []
    for _ in range(10):
        fr.append(c.latest().astype(np.float32)); time.sleep(0.07)
    c.close()
    cv2.imwrite(f"{sys.argv[1]}_{view}.png", cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR))
    print(view, "saved")
