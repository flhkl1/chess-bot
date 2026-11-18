"""Offscreen MuJoCo video recorder (H.264 mp4 via ffmpeg). Attach to the world clock as a control-tick hook.
Optional inset (a second camera, e.g. the overhead view, in a corner) and a caption line (set `rec.caption`)."""
from __future__ import annotations

import subprocess

import cv2
import mujoco
import numpy as np


class Recorder:
    def __init__(self, world, path, cam="threeq", size=(960, 540), fps=25, every=2, inset=None, inset_frac=0.30,
                 crf=28):
        self.w, self.cam, self.size, self.every, self.n = world, cam, size, every, 0
        self.inset, self.inset_frac = inset, inset_frac
        self.caption = ""
        self.r = mujoco.Renderer(world.m, size[1], size[0])
        self.r2 = None
        if inset:
            isz = (int(size[0] * inset_frac), int(size[1] * inset_frac))
            self.r2 = mujoco.Renderer(world.m, isz[1], isz[0])
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
             "-r", str(fps), "-i", "-", "-an", "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", str(crf),
             "-preset", "veryfast", str(path)], stdin=subprocess.PIPE)
        world.clock.hooks.append(self)

    def __call__(self, srv):
        self.n += 1
        if self.n % self.every == 0:
            self.frame()

    def frame(self):
        self.r.update_scene(self.w.d, camera=self.cam)
        img = self.r.render().copy()
        if self.r2 is not None:
            self.r2.update_scene(self.w.d, camera=self.inset)
            ins = self.r2.render()
            h, wd = ins.shape[:2]
            img[8:8 + h, img.shape[1] - wd - 8:img.shape[1] - 8] = ins
            cv2.rectangle(img, (img.shape[1] - wd - 8, 8), (img.shape[1] - 8, 8 + h), (255, 255, 255), 1)
        if self.caption:
            cv2.putText(img, self.caption, (12, img.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, self.caption, (12, img.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        self.proc.stdin.write(img.tobytes())

    def close(self):
        if self in self.w.clock.hooks:
            self.w.clock.hooks.remove(self)
        self.proc.stdin.close()
        self.proc.wait()


class Trace:
    """Cheap recorder: stores qpos every `every` control ticks (+ caption) so the video can be rendered afterwards, in
    parallel and independently of planning (software GL rendering is the slow part). `save(path)`; render_trace() below."""

    def __init__(self, world, every=2, arm=None, style="walnut"):
        self.w, self.every, self.n = world, every, 0
        self.q, self.cap = [], []
        self.caption = ""
        self.meta = dict(layout=world.L, arm=arm or world.arm, style=style)
        world.clock.hooks.append(self)

    def __call__(self, srv):
        self.n += 1
        if self.n % self.every == 0:
            self.q.append(self.w.d.qpos.astype(np.float32).copy())
            self.cap.append(self.caption)

    def hold(self, frames=40):
        for _ in range(frames):
            self.q.append(self.q[-1].copy())
            self.cap.append(self.caption)

    def save(self, path):
        import pickle
        np.savez_compressed(path, q=np.array(self.q), cap=np.array(self.cap), meta=np.frombuffer(pickle.dumps(self.meta), np.uint8))


def _render_chunk(args):
    path, lo, hi, out, cam, size, inset, crf = args
    import pickle

    from . import scene
    z = np.load(path, allow_pickle=False)
    meta = pickle.loads(z["meta"].tobytes())
    model, _ = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
    d = mujoco.MjData(model)

    class _W:
        pass
    w = _W()
    w.m, w.d, w.clock = model, d, type("C", (), {"hooks": []})()
    rec = Recorder(w, out, cam=cam, size=size, fps=25, every=1, inset=inset, crf=crf)
    for i in range(lo, hi):
        d.qpos[:] = z["q"][i]
        mujoco.mj_forward(model, d)
        rec.caption = str(z["cap"][i])
        rec.frame()
    rec.close()
    return out


def render_trace(path, out, cam="threeq", size=(960, 540), inset="overhead", workers=6, crf=28):
    """Render a Trace .npz to an H.264 mp4 using `workers` processes (frame ranges) and concatenate."""
    import concurrent.futures as cf
    import os
    import tempfile
    n = len(np.load(path)["q"])
    tmp = tempfile.mkdtemp()
    k = max(1, workers)
    edges = np.linspace(0, n, k + 1).astype(int)
    jobs = [(path, int(a), int(b), os.path.join(tmp, f"p{i}.mp4"), cam, size, inset, crf) for i, (a, b) in enumerate(zip(edges[:-1], edges[1:])) if b > a]
    with cf.ProcessPoolExecutor(max_workers=k) as ex:
        parts = list(ex.map(_render_chunk, jobs))
    lst = os.path.join(tmp, "list.txt")
    open(lst, "w").write("".join(f"file '{p}'\n" for p in parts))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", out], check=True)
    for p in parts:
        os.remove(p)
