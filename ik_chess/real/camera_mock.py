"""Synthetic wrist camera for tests and rehearsal: renders a dark disc where a piece stands, seen from the pose the
mock arm currently has (twin FK x hand-eye mount)."""
from __future__ import annotations

import numpy as np

from . import refine as R


class _Cam:
    def __init__(self, get_session, driver, mount, K, offset, size=(1280, 720)):
        self.get, self.d, self.mount, self.K, self.off, self.size = get_session, driver, mount, K, np.asarray(offset), size

    def latest(self, raw=False, max_age=1.0):
        import cv2
        s = self.get()
        q = self.d.read_q()
        Tbc = R.camera_pose_base(s.twin.kin, q[:5], self.mount)
        img = np.full((self.size[1], self.size[0], 3), 120, np.uint8)
        for sq, name in s.twin.player.sq2name.items():
            pass
        # one piece on the square nearest the optical axis
        L = s.twin.L
        best = min((L.square_xy(a + str(b)) for a in "abcdefgh" for b in range(1, 9)),
                   key=lambda c: np.linalg.norm(c - Tbc[:2, 3] - (Tbc[:2, :2] @ [0, 0])))
        xy = best + self.off
        uv, z = R.project_points(Tbc, self.K, np.array([[xy[0], xy[1], L.board_top + 0.02]]))
        if z[0] > 0:
            cv2.circle(img, (int(uv[0, 0]), int(uv[0, 1])), max(3, int(0.012 * self.K[0, 0] / z[0])), (20, 20, 20), -1)
        return img

    def close(self):
        pass


def make_wrist_cam(get_session, driver, mount, K, piece_xy_offset=(0.0, 0.0)):
    return _Cam(get_session, driver, mount, K, piece_xy_offset)
