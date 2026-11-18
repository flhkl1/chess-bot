import sys
sys.path.insert(0, "src/pieces/camera")
import numpy as np
from geom import F, H, W, board_corners_px, pose_from_corners
from fit import place


def test_pose_roundtrip():
    for e, a in [(40, 0), (55, 135), (70, 270), (85, 45)]:
        cam, d, ok = place(e, a)
        assert ok
        e2, a2 = pose_from_corners(board_corners_px(cam), W, H, F)
        assert abs(e2 - e) < 0.6 and min(abs(a2 - a), 360 - abs(a2 - a)) < 1.5, (e, a, e2, a2)


if __name__ == "__main__":
    test_pose_roundtrip(); print("ok")
