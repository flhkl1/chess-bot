"""Render trials saved by diag_eval.py (traces.npz: one qpos trace per trial, 15 Hz) in Kripner's stock sim: a contact sheet
(overhead + wrist at 6 times) per trial and an mp4 of the overhead view.

  cd <vla-chess> && MUJOCO_GL=egl PYTHONPATH=. python /path/to/render_trace.py <eval dir> [--trials 0 1]
"""
import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import mujoco  # noqa: E402

from chess.sim import scene  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("eval_dir", type=Path)
ap.add_argument("--trials", type=int, nargs="*")
ap.add_argument("--hz", type=float, default=15.0)
a = ap.parse_args()
Z = np.load(a.eval_dir / "traces.npz")
model, smeta = scene.build()
d = mujoco.MjData(model)
r = mujoco.Renderer(model, height=scene.CAM_H, width=scene.CAM_W)


def frame(q):
    d.qpos[:] = q
    mujoco.mj_forward(model, d)
    out = []
    for cam in (scene.OVERHEAD_CAM, scene.WRIST_CAM):
        r.update_scene(d, camera=cam)
        out.append(r.render().copy())
    return np.concatenate(out, axis=1)


import cv2  # noqa: E402

for key in Z.files:
    i = int(key[1:])
    if a.trials and i not in a.trials:
        continue
    T = Z[key]
    idx = np.linspace(0, len(T) - 1, 6).astype(int)
    rows = []
    for j in idx:
        f = frame(T[j]).copy()
        cv2.putText(f, f"trial {i}  t={j / a.hz:.1f}s", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        rows.append(f[::2, ::2])
    sheet = np.concatenate([np.concatenate(rows[:3], axis=0), np.concatenate(rows[3:], axis=0)], axis=1)
    cv2.imwrite(str(a.eval_dir / f"sheet_trial{i}.png"), sheet[:, :, ::-1])
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{scene.CAM_W * 2}x{scene.CAM_H}",
                          "-r", "15", "-i", "-", "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", str(a.eval_dir / f"trial{i}.mp4")], stdin=subprocess.PIPE)
    for q in T:
        p.stdin.write(frame(q).tobytes())
    p.stdin.close()
    p.wait()
    print("rendered trial", i, len(T), "ticks", flush=True)
