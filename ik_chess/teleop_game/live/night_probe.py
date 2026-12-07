"""Can the overhead and side cameras see the board in a dark room? Cameras only: the arm is not touched.

For each fixed camera it tries the longest exposure at full gain, in the game's format (MJPG 1280x720) and
uncompressed (YUYV, brightness channel only). It measures the real frame rate: a long exposure only takes effect if
the frame rate drops. Then it averages a run of frames into one picture. Every control it touches is put back and
read back afterwards.

    scripts/long_arm/ik_py.sh ../teleop_game/night_probe.py [--secs 6] [--out DIR] [--cams overhead,diagonal]
"""
from __future__ import annotations

import argparse
import ctypes
import fcntl
import os
import sys
import time
from pathlib import Path

REPO = Path.home() / "Desktop/chess/chess-bot-long-arm"
os.chdir(REPO)
sys.path.insert(0, "ik_chess")

import cv2  # noqa: E402
import numpy as np  # noqa: E402


class QueryCtrl(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32), ("type", ctypes.c_uint32), ("name", ctypes.c_char * 32),
                ("minimum", ctypes.c_int32), ("maximum", ctypes.c_int32), ("step", ctypes.c_int32),
                ("default_value", ctypes.c_int32), ("flags", ctypes.c_uint32), ("reserved", ctypes.c_uint32 * 2)]


class Ctrl(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32), ("value", ctypes.c_int32)]


VIDIOC_QUERYCTRL, VIDIOC_G_CTRL, VIDIOC_S_CTRL = 0xC0445624, 0xC008561B, 0xC008561C
CID = {"auto": 0x009A0901, "exp": 0x009A0902, "prio": 0x009A0903, "gain": 0x00980913, "bright": 0x00980900}


class V4l2:
    """Controls through the device node (works while OpenCV streams from it)."""

    def __init__(self, path):
        self.fd = os.open(os.path.realpath(path), os.O_RDWR | os.O_NONBLOCK)

    def query(self, name):
        q = QueryCtrl(id=CID[name])
        try:
            fcntl.ioctl(self.fd, VIDIOC_QUERYCTRL, q)
        except OSError:
            return None
        return {"min": q.minimum, "max": q.maximum, "default": q.default_value}

    def get(self, name):
        c = Ctrl(id=CID[name])
        try:
            fcntl.ioctl(self.fd, VIDIOC_G_CTRL, c)
        except OSError:
            return None
        return c.value

    def set(self, name, value):
        c = Ctrl(id=CID[name], value=int(value))
        try:
            fcntl.ioctl(self.fd, VIDIOC_S_CTRL, c)
            return True
        except OSError as e:
            print(f"    set {name}={value}: {e}")
            return False

    def close(self):
        os.close(self.fd)


def stretch(f):
    lo, hi = np.percentile(f, 1.0), np.percentile(f, 99.7)
    g = np.clip((f - lo) / max(hi - lo, 1e-3), 0, 1) ** 0.6
    return (g * 255).astype(np.uint8)


def run_variant(path, v4, rng, fourcc, size, fps_req, secs, bright=None):
    cap = cv2.VideoCapture(os.path.realpath(path), cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
    cap.set(cv2.CAP_PROP_FPS, fps_req)
    raw_y = fourcc == "YUYV"
    if raw_y:
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    try:
        ok, _ = cap.read()
        if not ok:
            return {"error": "no frames"}, None, None
        size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        v4.set("auto", 1)
        v4.set("exp", rng["exp"]["max"])
        v4.set("gain", rng["gain"]["max"])
        if bright is not None:
            v4.set("bright", bright)
        t_set = time.time()
        n_settle = 0
        while time.time() - t_set < 2.0 or n_settle < 3:      # frames already in flight used the old exposure
            cap.read()
            n_settle += 1
            if time.time() - t_set > 12:
                break
        frames, ts = [], []
        t0 = time.time()
        while time.time() - t0 < secs or len(frames) < 3:
            ok, f = cap.read()
            if not ok:
                continue
            ts.append(time.time())
            if raw_y:
                if f.ndim == 3 and f.shape[2] == 2:
                    f = f[..., 0]
                elif f.ndim == 2 and f.shape[0] == 1:
                    f = f.reshape(size[1], size[0] * 2)[:, ::2]
                elif f.ndim == 3:
                    f = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            else:
                f = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            frames.append(f.astype(np.float32))
            if time.time() - t0 > 20:
                break
        st = np.mean(frames, 0)
        one = frames[-1]
        fps = (len(ts) - 1) / max(ts[-1] - ts[0], 1e-3)
        res = {"fourcc": fourcc, "size": f"{one.shape[1]}x{one.shape[0]}", "fps_req": fps_req, "fps_real": round(fps, 2),
               "exp_now": v4.get("exp"), "gain_now": v4.get("gain"), "bright_now": v4.get("bright"),
               "n": len(frames), "one_mean": round(float(one.mean()), 2), "one_p99": round(float(np.percentile(one, 99)), 1),
               "one_max": int(one.max()), "stack_mean": round(float(st.mean()), 2),
               "stack_p99": round(float(np.percentile(st, 99)), 1),
               "noise_one": round(float(np.std(one - st)), 2)}
        return res, one, st
    finally:
        cap.release()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="calib/ik_real_long.json")
    ap.add_argument("--secs", type=float, default=6.0, help="seconds of frames to average per try")
    ap.add_argument("--cams", default="overhead,diagonal")
    ap.add_argument("--out", default=str(Path.home() / "Desktop/chess/teleop_game/night_probe"))
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    from real.cli import load as load_cfg
    from real.camlock import cameras_for_run, run_holds_cameras
    ns = argparse.Namespace(config=a.config, board_model=None, robot_color=None, port=None, record=None,
                            execute=False, hover=False, allow_nominal_board=False)
    cfg, _ = load_cfg(ns)
    if run_holds_cameras():
        print("another run holds the cameras (the game?): not probing")
        return
    srcs = {"overhead": cfg.cam_overhead, "diagonal": cfg.cam_diagonal, "wrist": cfg.cam_wrist}
    with cameras_for_run(out=print):
        for name in a.cams.split(","):
            path = srcs.get(name)
            if path is None:
                continue
            v4 = V4l2(path)
            orig = {k: v4.get(k) for k in ("auto", "exp", "gain", "bright", "prio")}
            rng = {k: v4.query(k) for k in ("exp", "gain", "bright")}
            print(f"{name}: {os.path.realpath(path)}  controls {orig}  ranges {rng}")
            br_hi = None
            if rng["bright"]:
                br_hi = int(rng["bright"]["default"] + 0.5 * (rng["bright"]["max"] - rng["bright"]["default"]))
            tries = [("mjpg30", "MJPG", (1280, 720), 30, None), ("mjpg5", "MJPG", (1280, 720), 5, None),
                     ("yuyv5", "YUYV", (640, 480), 5, None), ("yuyv5_bright", "YUYV", (640, 480), 5, br_hi)]
            try:
                for tag, fourcc, size, fps_req, br in tries:
                    if br is not None and br == orig["bright"]:
                        continue
                    if run_holds_cameras():
                        print("  the game took the cameras: stopping here")
                        break
                    res, one, st = run_variant(path, v4, rng, fourcc, size, fps_req, a.secs, br)
                    print(f"  {tag}: {res}")
                    if st is not None:
                        cv2.imwrite(str(out / f"{name}_{tag}_one.jpg"), stretch(one))
                        cv2.imwrite(str(out / f"{name}_{tag}_stack.jpg"), stretch(st))
                    if br is not None and orig["bright"] is not None:
                        v4.set("bright", orig["bright"])
            finally:
                for k in ("gain", "exp", "bright", "prio", "auto"):
                    if orig[k] is not None:
                        v4.set(k, orig[k])
                back = {k: v4.get(k) for k in orig}
                print(f"  restored: {back}  {'OK' if back == orig else 'DIFFERS from ' + str(orig)}")
                v4.close()
    print(f"pictures in {out}")


if __name__ == "__main__":
    main()
