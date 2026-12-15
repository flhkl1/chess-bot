"""main 2026-12-05: one still from each camera (overhead, diagonal, wrist) as the runs see them. No arm motion."""
import sys, time
from pathlib import Path
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
import cv2
from real.config import Config
from real.cameras import CvCamera
from real.white_balance import load
cfg = Config.load("calib/ik_real_long.json")
colour = load(cfg)
out = Path(sys.argv[1]); out.parent.mkdir(parents=True, exist_ok=True)
srcs = [("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal)]
w = getattr(cfg, "cam_wrist", None)
if w is not None:
    srcs.append(("wrist", w))
for v, src in srcs:
    try:
        c = CvCamera(src, cfg.cam_size, view=v, colour=colour)
        time.sleep(2.0)
        cv2.imwrite(f"{out}_{v}.jpg", cv2.cvtColor(c.latest(), cv2.COLOR_RGB2BGR))
        c.close()
        print(v, src, "ok")
    except Exception as e:
        print(v, src, "FAILED", e)
