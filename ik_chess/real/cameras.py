"""Cameras: a background-thread OpenCV grabber (MJPG, 1280x720), undistortion from the team's intrinsics JSON
(calib/camera_intrinsics_<name>.json, written by src/robot/calib_charuco.py), and a replay camera for tests.
Images are RGB uint8."""
from __future__ import annotations

import json
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

# ---- live frames and a camera lock, for the panel's Observe tab (remote-panel/observe.py) and the board-state service. Neither may
# ever fail or slow a run.
# Live frames (write_live): each device camera's newest frame, at most once a second, written atomically to LIVE_DIR:
#   <name>_full.jpg  full size, undistorted exactly like CvCamera.latest() serves it (JPEG q95, BGR as usual for a JPEG)
#   <name>.jpg       the same image 640 px wide (JPEG q70; the panel's tile)
#   <name>.json      {"t": capture time, "w", "h", "undistorted", "src", ...}, written after both images
# The camera lock: every process with a device camera open holds a SHARED flock on CAM_LOCK (taken before the open, waiting at
# most CAM_LOCK_WAIT_S, then opening anyway), so the panel's idle grabber (an EXCLUSIVE non-blocking flock, one short grab at a
# time) never opens a camera while a robot program has them, and a program starting during an idle grab waits for it (< ~1 s:
# it touches CAM_WANT and the grab lets go).
LIVE_DIR = Path(os.environ.get("CHESS_LIVE_DIR", Path.home() / "Desktop/chess/run_logs/live"))
LIVE_S, LIVE_W, LIVE_Q, LIVE_FULL_Q = 1.0, 640, 70, 95
CAM_LOCK = Path(os.environ.get("XDG_RUNTIME_DIR") or "/tmp") / "chess_cameras.lock"
CAM_WANT = CAM_LOCK.with_suffix(".want")          # touched by a program waiting for the lock: the idle grab stops at once
CAM_LOCK_WAIT_S = 5.0


def _note(msg):
    try:
        print(f"cameras: {msg}", file=sys.stderr, flush=True)
    except Exception:  # noqa: BLE001
        pass


def _replace(path, data: bytes):
    tmp = path.with_name(f".{path.name}.{os.getpid()}.{threading.get_ident()}.tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def write_live(name, bgr, t, undistort=None, src="run", full=True):
    """One frame's live files (see above). bgr: the frame as grabbed (after the colour correction CvCamera applies); t: its
    capture time; undistort: the camera's Undistort (None: served raw). Raises on failure: callers catch."""
    import cv2
    img, und = bgr, False
    if undistort is not None:
        try:
            img, und = undistort(bgr), True       # cv2.remap works per channel: the same pixels latest() serves (as RGB)
        except Exception as e:  # noqa: BLE001
            _note(f"live frame of {name} not undistorted ({e!r}): written raw")
    h, w = img.shape[:2]
    small = cv2.resize(img, (LIVE_W, round(h * LIVE_W / w)), interpolation=cv2.INTER_AREA) if w > LIVE_W else img
    LIVE_DIR.mkdir(parents=True, exist_ok=True)
    if full:
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, LIVE_FULL_Q])
        if not ok:
            raise RuntimeError("JPEG encode failed")
        _replace(LIVE_DIR / f"{name}_full.jpg", buf.tobytes())
    ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, LIVE_Q])
    if not ok:
        raise RuntimeError("JPEG encode failed")
    _replace(LIVE_DIR / f"{name}.jpg", buf.tobytes())
    meta = {"name": name, "t": round(t, 3), "w": w, "h": h, "undistorted": und, "full": f"{name}_full.jpg" if full else None,
            "thumb": f"{name}.jpg", "thumb_w": small.shape[1], "thumb_h": small.shape[0], "src": src, "pid": os.getpid(),
            "written": round(time.time(), 3)}
    _replace(LIVE_DIR / f"{name}.json", (json.dumps(meta) + "\n").encode())
    return meta


class _CamLock:
    """The shared camera lock, held while this process has any device camera open (released at the last close / exit)."""

    def __init__(self):
        self._mu, self._fd, self._n = threading.Lock(), None, 0

    def acquire(self):
        try:
            import fcntl
            with self._mu:
                self._n += 1
                if self._fd is not None:
                    return
                fd = os.open(CAM_LOCK, os.O_RDWR | os.O_CREAT, 0o666)
                t_end, asked = time.monotonic() + CAM_LOCK_WAIT_S, False
                while True:
                    try:
                        fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
                        break
                    except BlockingIOError:
                        if not asked:             # an idle grab has the cameras: ask it to stop now
                            asked = True
                            try:
                                CAM_WANT.touch()
                            except OSError:
                                pass
                        if time.monotonic() > t_end:
                            _note(f"{CAM_LOCK} still taken after {CAM_LOCK_WAIT_S:g} s: opening the cameras anyway")
                            break
                        time.sleep(0.05)
                self._fd = fd
        except Exception as e:  # noqa: BLE001  (the lock only keeps the panel's idle grabs away; never a reason to fail)
            _note(f"camera lock not taken ({e!r}): opening the cameras anyway")

    def release(self):
        try:
            with self._mu:
                self._n = max(0, self._n - 1)
                if self._n == 0 and self._fd is not None:
                    os.close(self._fd)            # closing drops the flock
                    self._fd = None
        except Exception:  # noqa: BLE001
            pass


class _LiveFrames:
    """The grab loops hand over a reference at most every LIVE_S per camera (no copy, never blocks); one daemon thread does the
    undistortion, encoding and writing (write_live). Errors are reported once and otherwise ignored."""

    def __init__(self):
        self._cv, self._pending, self._last = threading.Condition(), {}, {}
        self._th, self._warned = None, False

    def offer(self, name, bgr, t=None, undistort=None):
        try:
            m = time.monotonic()
            if m - self._last.get(name, -1e9) < LIVE_S:
                return
            self._last[name] = m
            with self._cv:
                self._pending[name] = (bgr, t or time.time(), undistort)   # a camera's previous frame, if still waiting, is dropped
                if self._th is None:
                    self._th = threading.Thread(target=self._run, name="live-frames", daemon=True)
                    self._th.start()
                self._cv.notify()
        except Exception as e:  # noqa: BLE001
            self._warn(e)

    def _run(self):
        while True:
            try:
                with self._cv:
                    while not self._pending:
                        self._cv.wait()
                    name, (bgr, t, undistort) = self._pending.popitem()
                write_live(name, bgr, t, undistort)
            except Exception as e:  # noqa: BLE001
                self._warn(e)
                time.sleep(1.0)

    def _warn(self, e):
        if not self._warned:
            self._warned = True
            _note(f"live frames not written ({e!r}); the cameras carry on")


_CAM_LOCK, _LIVE = _CamLock(), _LiveFrames()


def _is_device(src):
    return isinstance(src, int) or str(src).startswith("/dev/")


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
        self._locked = _is_device(src)
        self._live = (view or Path(str(source)).name) if self._locked else None     # the Observe tab's name for it
        if self._locked:
            _CAM_LOCK.acquire()
        try:
            self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if isinstance(src, int) else cv2.VideoCapture(src)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            if not self.cap.isOpened():
                raise RuntimeError(f"cannot open camera {source!r}")
        except BaseException:
            if self._locked:
                self._locked = False
                _CAM_LOCK.release()
            raise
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
                if self._live is not None:
                    _LIVE.offer(self._live, bgr, self._t, self.undistort)     # live files (throttled, never raises, never blocks)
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
        if self._locked:
            self._locked = False
            _CAM_LOCK.release()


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
