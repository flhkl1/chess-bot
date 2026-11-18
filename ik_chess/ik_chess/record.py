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
