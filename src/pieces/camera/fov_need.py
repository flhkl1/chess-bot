"""Smallest horizontal FOV (pinhole, rectified) that keeps the board prism in frame with a 2% margin, for 16:9 and 4:3 sensors.
python fov_need.py candidates.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from fit import prism
from geom import Cam, KRIPNER


def min_hfov(cam, aspect, margin=0.02, top=63.0):
    P = prism(top)
    Pc = P @ cam.R.T + cam.t
    xy = Pc[:, :2] / Pc[:, 2:3]               # normalised image coords
    wh = 0.5 - margin * 1.0
    # image half-width in normalised units = tan(hfov/2); half-height = tan(hfov/2)/aspect
    need_x = np.abs(xy[:, 0]).max() / (1 - 2 * margin)
    need_y = np.abs(xy[:, 1]).max() * aspect / (1 - 2 * margin)
    return float(np.degrees(2 * np.arctan(max(need_x, need_y)))), ("height-limited" if need_y > need_x else "width-limited")


if __name__ == "__main__":
    c = json.load(open(sys.argv[1]))
    c["kripner"] = dict(C=KRIPNER["t"], look_at=KRIPNER["look_at"])
    for n, v in c.items():
        cam = Cam(v["C"], v["look_at"])
        print(n, "16:9 %.0f deg %s" % min_hfov(cam, 16 / 9), "| 4:3 %.0f deg %s" % min_hfov(cam, 4 / 3))
