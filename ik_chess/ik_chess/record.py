"""Offscreen MuJoCo video recorder (H.264 mp4 via ffmpeg). Attach to a Servo as a control-tick hook."""
from __future__ import annotations

import subprocess

import mujoco
import numpy as np


class Recorder:
    def __init__(self, world, path, cam="view2", size=(960, 540), fps=25, every=2, caption=None):
        self.w, self.cam, self.size, self.every, self.n = world, cam, size, every, 0
        self.r = mujoco.Renderer(world.m, size[1], size[0])
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
             "-r", str(fps), "-i", "-", "-an", "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "26",
             "-preset", "veryfast", str(path)], stdin=subprocess.PIPE)
        world.srv.hooks.append(self)

    def __call__(self, srv):
        self.n += 1
        if self.n % self.every == 0:
            self.frame()

    def frame(self):
        self.r.update_scene(self.w.d, camera=self.cam)
        self.proc.stdin.write(self.r.render().tobytes())

    def close(self):
        if self in self.w.srv.hooks:
            self.w.srv.hooks.remove(self)
        self.proc.stdin.close()
        self.proc.wait()
