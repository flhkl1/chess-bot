import sys, time
from pathlib import Path
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
import cv2
from real.config import Config
from real.cameras import CvCamera
from real.white_balance import load
cfg = Config.load("calib/ik_real_long.json"); colour = load(cfg)
out = Path(sys.argv[1]); out.parent.mkdir(parents=True, exist_ok=True)
side = "/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0"
for v, src in (("overhead", cfg.cam_overhead), ("side", side), ("wrist", cfg.cam_wrist)):
    try:
        c = CvCamera(src, cfg.cam_size, view=("diagonal" if v == "side" else v), colour=(None if v == "side" else colour))
        time.sleep(2.0); cv2.imwrite(f"{out}_{v}.jpg", cv2.cvtColor(c.latest(), cv2.COLOR_RGB2BGR)); c.close(); print(v, "ok")
    except Exception as e:
        print(v, "FAILED", e)
