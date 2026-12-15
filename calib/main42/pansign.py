import sys, numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json")
tw = Twin(cfg, load_model(cfg.board_model))
for pan in (0.0, 45.0, -45.0):
    q = np.radians(np.array([pan, -4.0, 72.0, -90.0, 0.0]))
    p = tw.tcp_of(q) * 1000.0
    print(f"pan {pan:+.0f} deg -> TCP x {p[0]:+.0f} y {p[1]:+.0f} z {p[2]:+.0f} mm")
