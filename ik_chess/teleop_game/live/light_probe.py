"""Can the robot PC light the board itself? Cameras only: the arm is not touched.

Measures each rig camera's brightness (the game's own 'light' number, 0-255) with the
screen as it is, with a full-white window on the robot PC's monitor, and after it closes.
Saves one frame per camera per phase to --out, for a look on the robot PC.

    scripts/long_arm/ik_py.sh ../teleop_game/light_probe.py [--secs 4] [--out DIR]
"""
from __future__ import annotations

import argparse
import glob
import os
import subprocess
import sys
import time
from pathlib import Path

REPO = Path.home() / "Desktop/chess/chess-bot-long-arm"
os.chdir(REPO)
sys.path.insert(0, "ik_chess")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

# A plain full-screen white window. Any key or click closes it, and it closes itself after argv[1] s.
WHITE = r'''
import sys, gi
gi.require_version("Gtk", "3.0")
from gi.repository import Gtk, Gdk, GLib
css = Gtk.CssProvider(); css.load_from_data(b"window { background-color: #ffffff; }")
Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), css, Gtk.STYLE_PROVIDER_PRIORITY_USER)
w = Gtk.Window(title="chess robot light")
w.set_keep_above(True)
for sig in ("key-press-event", "button-press-event", "destroy"):
    w.connect(sig, lambda *a: Gtk.main_quit())
w.fullscreen(); w.show_all(); w.present()
GLib.timeout_add_seconds(int(sys.argv[1]), lambda: Gtk.main_quit())
Gtk.main()
'''


def white_window(secs: int, backend: str) -> subprocess.Popen:
    uid = os.getuid()
    env = dict(os.environ, XDG_RUNTIME_DIR=f"/run/user/{uid}", WAYLAND_DISPLAY="wayland-0", DISPLAY=":0", GDK_BACKEND=backend)
    auth = sorted(glob.glob(f"/run/user/{uid}/.mutter-Xwaylandauth.*"))
    if auth:
        env["XAUTHORITY"] = auth[-1]
    return subprocess.Popen(["/usr/bin/python3", "-c", WHITE, str(secs)], env=env, stderr=subprocess.PIPE, text=True)


def measure(rig: dict, phase: str, out: Path) -> dict:
    res = {}
    for name, cam in rig.items():
        vals, top, f = [], [], None
        for _ in range(5):
            try:
                f = cam.latest(raw=True, max_age=2.0)
            except Exception:  # noqa: BLE001  (a stale camera: report what we have)
                time.sleep(0.2)
                continue
            h, w = f.shape[:2]
            small = cv2.resize(f, (384, int(round(384 * h / w))), interpolation=cv2.INTER_AREA)
            vals.append(float(small[::8, ::8].mean()))
            top.append(float(np.percentile(small, 99)))
            time.sleep(0.25)
        if f is not None:
            cv2.imwrite(str(out / f"{phase}_{name}.jpg"), cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
        res[name] = (round(float(np.mean(vals)), 1) if vals else None, round(float(np.mean(top)), 1) if top else None)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="calib/ik_real_long.json")
    ap.add_argument("--secs", type=int, default=4, help="seconds of white screen before measuring")
    ap.add_argument("--out", default=str(Path.home() / "Desktop/chess/teleop_game/light_probe"))
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    from real.cli import load as load_cfg
    from real.cameras import open_rig
    from real.camlock import cameras_for_run
    ns = argparse.Namespace(config=a.config, board_model=None, robot_color=None, port=None, record=None,
                            execute=False, hover=False, allow_nominal_board=False)
    cfg, _ = load_cfg(ns)
    rows = {}
    with cameras_for_run(out=print):
        rig = open_rig(cfg, undistort=False)
        try:
            time.sleep(3.0)
            rows["screen as is"] = measure(rig, "before", out)
            win, backend = None, None
            for backend in ("x11", "wayland"):
                win = white_window(a.secs + 8, backend)
                time.sleep(1.5)
                if win.poll() is None:
                    break
                print(f"white window ({backend}) failed: {win.stderr.read()[-300:]}")
                win = None
            if win is None:
                print("no white window: nothing to compare")
            else:
                print(f"white window up ({backend})")
                time.sleep(max(a.secs - 1.5, 1.0))
                rows["white screen"] = measure(rig, "white", out)
                win.terminate()
                win.wait(5)
                time.sleep(2.5)
                rows["after"] = measure(rig, "after", out)
        finally:
            for cam in rig.values():
                cam.close()
    print("brightness per camera (mean / 99th percentile, 0-255; the game calls the room dark below 18):")
    for phase, res in rows.items():
        print(f"  {phase:13s} " + "  ".join(f"{n} {m}/{t}" for n, (m, t) in sorted(res.items())))
    print(f"frames in {out}")


if __name__ == "__main__":
    main()
