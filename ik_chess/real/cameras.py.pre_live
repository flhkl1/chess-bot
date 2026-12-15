"""Cameras: a background-thread OpenCV grabber (MJPG, 1280x720), undistortion from the team's intrinsics JSON
(calib/camera_intrinsics_<name>.json, written by src/robot/calib_charuco.py), and a replay camera for tests.
Images are RGB uint8."""
from __future__ import annotations

import json
import threading
import time
from pathlib import Path

import numpy as np


def load_intrinsics(path):
    d = json.loads(Path(path).read_text())
    K = np.array([[d["fx"], 0, d["cx"]], [0, d["fy"], d["cy"]], [0, 0, 1.0]])
    return K, np.array(d["dist_coeffs"], float), tuple(d["image_size"])


class Undistort:
    def __init__(self, path):
        import cv2
        self.K, self.dist, self.size = load_intrinsics(path)
        self.newK, _ = cv2.getOptimalNewCameraMatrix(self.K, self.dist, self.size, 0)
        self.maps = cv2.initUndistortRectifyMap(self.K, self.dist, None, self.newK, self.size, cv2.CV_16SC2)

    def __call__(self, rgb):
        import cv2
        if rgb.shape[1::-1] != self.size:
            raise ValueError(f"frame {rgb.shape[1::-1]} != calibrated size {self.size}")
        return cv2.remap(rgb, *self.maps, cv2.INTER_LINEAR)


class CvCamera:
    def __init__(self, source, size=(1280, 720), fps=30, undistort: Undistort | None = None, view=None, colour=None):
        import cv2
        src = int(source) if str(source).isdigit() else source
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if isinstance(src, int) else cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {source!r}")
        self.view, self.colour = view, colour or {}
        if view in self.colour:                 # locked exposure + white balance (white_balance.py)
            from .white_balance import apply_controls
            apply_controls(self.cap, view, self.colour)
        self.undistort, self._frame, self._t = undistort, None, 0.0
        self._lock, self._stop = threading.Lock(), False
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _loop(self):
        import cv2
        while not self._stop:
            ok, bgr = self.cap.read()
            if ok:
                if self.view in self.colour:
                    from .white_balance import correct
                    bgr = correct(bgr, self.view, self.colour)
                with self._lock:
                    self._frame, self._t = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), time.time()
            else:
                time.sleep(0.01)

    def latest(self, raw=False, max_age=1.0):
        t0 = time.time()
        while self._frame is None and time.time() - t0 < 3.0:
            time.sleep(0.02)
        with self._lock:
            f, t = self._frame, self._t
        if f is None or time.time() - t > max_age:
            raise RuntimeError("camera frame missing or stale")
        return f if (raw or self.undistort is None) else self.undistort(f)

    def burst(self, n, raw=False, max_age=1.0, timeout=2.0):
        """n frames in capture order, each newer than the one before: the latest one, then the camera's next n - 1 (about
        (n - 1) / fps seconds)."""
        out, t_last = [], 0.0
        t_end = time.time() + timeout
        while len(out) < n:
            with self._lock:
                f, t = self._frame, self._t
            if f is not None and t > t_last and (out or time.time() - t <= max_age):
                out.append(f)
                t_last = t
            elif time.time() > t_end:
                raise RuntimeError("camera frame missing or stale" if not out else "camera gives no new frames")
            else:
                time.sleep(0.002)
        return out if (raw or self.undistort is None) else [self.undistort(f) for f in out]

    def close(self):
        self._stop = True
        self._th.join(timeout=1)
        self.cap.release()


class ReplayCamera:
    """Serves images from a list / callable (tests, rehearsal on recorded frames)."""

    def __init__(self, frames):
        self.frames, self.i = frames, 0

    def latest(self, raw=False, max_age=1.0):
        f = self.frames(self.i) if callable(self.frames) else self.frames[min(self.i, len(self.frames) - 1)]
        return f

    def burst(self, n, raw=False, max_age=1.0):
        return [self.latest(raw)] * n

    def close(self):
        pass


def open_rig(cfg, undistort=True) -> dict:
    from .white_balance import load
    colour = load(cfg)
    rig = {}
    for name, src in (("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal), ("wrist", cfg.cam_wrist)):
        if src is None:
            continue
        p = Path(cfg.intrinsics_dir) / f"camera_intrinsics_{name}.json"
        und = Undistort(p) if undistort and p.exists() else None
        rig[name] = CvCamera(src, cfg.cam_size, undistort=und, view=name, colour=colour)
    return rig
