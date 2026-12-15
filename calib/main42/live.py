"""Live overhead view on the robot PC's screen for aiming the camera (main 2026-12-05). q or Esc closes it and frees the camera."""
import sys, time
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
import cv2
from real.config import Config
from real.cameras import CvCamera
from real.white_balance import load
cfg = Config.load("calib/ik_real_long.json")
c = CvCamera(cfg.cam_overhead, cfg.cam_size, view="overhead", colour=load(cfg))
t_end = time.time() + 20 * 60
win = "OVERHEAD camera (live) - aim it so the parked arm hides no square - press q to close"
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
while time.time() < t_end:
    f = cv2.cvtColor(c.latest(), cv2.COLOR_RGB2BGR)
    h, w = f.shape[:2]
    for k in (1, 2):
        cv2.line(f, (w * k // 3, 0), (w * k // 3, h), (0, 255, 255), 1); cv2.line(f, (0, h * k // 3), (w, h * k // 3), (0, 255, 255), 1)
    cv2.imshow(win, f)
    if (cv2.waitKey(30) & 0xFF) in (ord("q"), 27):
        open("calib/main42/live.done", "w").write("closed by the user\n")
        break
c.close(); cv2.destroyAllWindows()
