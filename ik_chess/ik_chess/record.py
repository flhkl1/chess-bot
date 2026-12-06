"""Offscreen MuJoCo video recorder (H.264 mp4 via ffmpeg). Attach to the world clock as a control-tick hook.
Optional inset (a second camera, e.g. the overhead view, in a corner) and a caption line (set `rec.caption`)."""
from __future__ import annotations

import os
import subprocess

import cv2
import mujoco
import numpy as np

from . import armcolors
from . import clock as ckmod
from . import springviz


NVENC_CQ_OFFSET = 6


def video_codec_args(crf=18, encoder=None):
    """ffmpeg encoder arguments. `encoder` (default: $IK_ENCODER, else libx264): 'libx264' = CPU, CRF `crf`, preset veryfast;
    'nvenc' = h264_nvenc on the GPU, constant-quality VBR at cq = crf + NVENC_CQ_OFFSET. Measured on az95c (scripts/encode_quality.py, 3 clips):
    cq 24 beats libx264 CRF 18 on PSNR (+2 dB) and SSIM (+0.003) at ~25% more bytes; cq 26 ties it."""
    encoder = encoder or os.environ.get("IK_ENCODER", "libx264")
    if encoder == "nvenc":
        return ["-vcodec", "h264_nvenc", "-pix_fmt", "yuv420p", "-preset", "p7", "-tune", "hq", "-rc", "vbr", "-cq", str(crf + NVENC_CQ_OFFSET), "-b:v", "0",
                "-spatial-aq", "1", "-temporal-aq", "1", "-rc-lookahead", "20"]
    return ["-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", str(crf), "-preset", "veryfast"]


def draw_caption(img, lines, height_ref=None):
    """Small caption (in place): font height 2 % of the frame, white fill, 1 px-wide dark outline ring, soft blurred drop shadow, no box."""
    H = height_ref or img.shape[0]                      # `height_ref`: size the text for a frame of this height (e.g. labels on a tile of a larger canvas)
    font = cv2.FONT_HERSHEY_DUPLEX
    th = 0.02 * H
    scale = th / cv2.getTextSize("Hg", font, 1.0, 1)[0][1]
    lh = int(th * 1.35)
    pad = int(th * 0.4)
    pos = [(int(th * 0.7), pad + int(th) + i * lh) for i in range(len(lines))]
    sh = np.zeros(img.shape[:2], np.float32)
    for l, p in zip(lines, pos):
        cv2.putText(sh, l, p, font, scale, 1.0, 5, cv2.LINE_AA)
    sh = cv2.GaussianBlur(sh, (0, 0), th * 0.3)
    img[:] = (img * (1 - 0.6 * np.clip(sh, 0, 1))[..., None]).astype(np.uint8)
    for l, p in zip(lines, pos):
        cv2.putText(img, l, p, font, scale, (10, 10, 10), 3, cv2.LINE_AA)
        cv2.putText(img, l, p, font, scale, (245, 245, 245), 1, cv2.LINE_AA)


class Recorder:
    def __init__(self, world, path, cam="threeq", size=(960, 540), fps=25, every=2, inset=None, inset_frac=0.30,
                 crf=28, clock_inset=True, encoder=None, small_text=True, arm_colors=armcolors.DEFAULT):
        self.small_text = small_text
        armcolors.apply(world.m, arm_colors)
        self.w, self.cam, self.size, self.every, self.n = world, cam, size, every, 0
        self.inset, self.inset_frac = inset, inset_frac
        self.caption = ""
        self.r = mujoco.Renderer(world.m, size[1], size[0])
        self.r2 = None
        self.r3 = None
        self.clk_row = None                 # chess-clock state row to show (replay); None = read the live world.chess_clock
        self.disp = ckmod.Display(world.m) if world.m.ngeom and any(world.m.geom(i).name == "ck_w_0_a" for i in range(world.m.ngeom)) else None
        if self.disp is not None and clock_inset:
            csz = (int(size[0] * 0.30), int(size[1] * 0.30 * 0.62))
            self.r3 = mujoco.Renderer(world.m, csz[1], csz[0])
        if inset:
            isz = (int(size[0] * inset_frac), int(size[1] * inset_frac))
            self.r2 = mujoco.Renderer(world.m, isz[1], isz[0])
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
             "-r", str(fps), "-i", "-", "-an", *video_codec_args(crf, encoder), str(path)], stdin=subprocess.PIPE)
        world.clock.hooks.append(self)

    def __call__(self, srv):
        self.n += 1
        if self.n % self.every == 0:
            self.frame()

    @staticmethod
    def _fog(*rs):
        for r_ in rs:
            if r_ is not None:
                r_.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = True        # the cream studio fog (envscene); a no-op when the model has none

    def frame(self):
        self._fog(self.r, self.r2, self.r3)
        row = self.clk_row
        if row is None and hasattr(self.w, "chess_clock"):
            row = self.w.chess_clock.row()
        if row is not None and self.disp is not None:
            self.disp.apply(row)
        self.r.update_scene(self.w.d, camera=self.cam)
        springviz.draw(self.r.scene, self.w.m, self.w.d)
        img = self.r.render().copy()
        if self.r2 is not None:
            self.r2.update_scene(self.w.d, camera=self.inset)
            springviz.draw(self.r2.scene, self.w.m, self.w.d)
            ins = self.r2.render()
            h, wd = ins.shape[:2]
            img[8:8 + h, img.shape[1] - wd - 8:img.shape[1] - 8] = ins
            cv2.rectangle(img, (img.shape[1] - wd - 8, 8), (img.shape[1] - 8, 8 + h), (255, 255, 255), 1)
        if self.r3 is not None and row is not None:                   # close-up of the clock head, bottom right
            self.r3.update_scene(self.w.d, camera="clockcam")
            springviz.draw(self.r3.scene, self.w.m, self.w.d)
            cc = self.r3.render()
            h, wd = cc.shape[:2]
            y0, x0 = img.shape[0] - h - 8, img.shape[1] - wd - 8
            img[y0:y0 + h, x0:x0 + wd] = cc
            cv2.rectangle(img, (x0, y0), (x0 + wd, y0 + h), (255, 255, 255), 1)
        self._caption(img)
        self.proc.stdin.write(img.tobytes())

    def _caption(self, img):
        """Caption: `small_text` (default) = at most two short lines, font ~2 % of the frame height, top left, white with a dark outline and a soft
        shadow and NO background box (a raised arm stays visible behind it); `small_text=False` = the old large outlined text."""
        lines = [l for l in self.caption.split("\n") if l]
        if not lines:
            return
        H, W = img.shape[:2]
        if not self.small_text:
            sc = W / 960.0
            for i, l in enumerate(lines):
                y = int(26 * sc) + int(i * 26 * sc)
                cv2.putText(img, l, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62 * sc, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(img, l, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62 * sc, (255, 255, 255), 1, cv2.LINE_AA)
            return
        if len(lines) > 2:                                  # game | move on the first line, the status on the second
            lines = ["  |  ".join(lines[:2])] + lines[2:3]
        draw_caption(img, lines)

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
        self.q, self.cap, self.flag, self.ctrl, self.tau = [], [], [], [], []
        self.clk = []                         # chess-clock state row per frame (clock.ChessClock.row), empty when the world has no clock
        self.plans = []
        self.events = []
        self.plyarr = []
        self.aborted = []
        self.ply = 0
        self.caption = ""
        self.special = False
        self.meta = dict(layout=world.L, arm=arm or world.arm, style=style)
        world.clock.hooks.append(self)

    def __call__(self, srv):
        self.n += 1
        if self.n % self.every == 0:
            self.q.append(self.w.d.qpos.astype(np.float32).copy())
            self.cap.append(self.caption)
            self.flag.append(self.special)
            self.ctrl.append(self._ctrl())
            self.tau.append(self._tau())
            self.plyarr.append(self.ply)
            cc = getattr(self.w, "chess_clock", None)
            self.clk.append(cc.row() if cc is not None else np.zeros(ckmod.ROW_N, np.float32))

    def _ctrl(self):
        out = np.zeros(12, np.float32)
        for k, rb in enumerate(self.w.meta["robots"][:2]):
            out[6 * k:6 * k + 6] = [self.w.d.ctrl[i] for i in rb["act"]]
        return out

    def _tau(self):
        out = np.zeros(12, np.float32)
        for k, rb in enumerate(self.w.meta["robots"][:2]):
            out[6 * k:6 * k + 6] = [self.w.d.qfrc_actuator[v] for v in rb["vadr"]]
        return out

    def attach_skills(self, skills):
        """Record the planned TCP polylines (approach / carry / retreat / press / park) with their trace-frame ranges."""
        for mo in skills:
            mo.plan_sink = self._on_plan

    def _on_plan(self, d):
        d = dict(d)
        d["f0"] = d.pop("t0_frame")
        d["f1"] = len(self.q) - 1
        d["ply"] = self.ply
        self.plans.append(d)

    def frames(self):
        return len(self.q)

    def hold(self, frames=40):
        for _ in range(frames if self.q else 0):
            self.q.append(self.q[-1].copy())
            self.cap.append(self.caption)
            self.flag.append(False)
            self.ctrl.append(self.ctrl[-1].copy())
            self.tau.append(self.tau[-1].copy())
            self.plyarr.append(self.ply)
            if self.clk:
                self.clk.append(self.clk[-1].copy())

    def mark(self):
        return len(self.q)

    def truncate(self, n):
        ev = [e for e in self.events if e["frame"] >= n]
        self.aborted.append(dict(ply=self.ply, f0=n, frames=len(self.q) - n, attempt=(ev[0]["attempt"] if ev else None), events=ev,
                                 q=np.array(self.q[n:], np.float32)))          # keep the aborted attempt (frames + events) for the arbiter
        self.events = [e for e in self.events if e["frame"] < n]
        del self.q[n:], self.cap[n:], self.flag[n:], self.ctrl[n:], self.tau[n:], self.plyarr[n:], self.clk[n:]
        self.plans = [p for p in self.plans if p["f1"] < n]
        self.n = n * self.every

    def save(self, path):
        import pickle
        import json
        cc = getattr(self.w, "chess_clock", None)
        extra = {}
        if cc is not None and len(self.clk) == len(self.q):
            extra = dict(clk=np.array(self.clk, np.float32), clock_events=np.str_(json.dumps(cc.events)), clock_tc=np.array([cc.tc.base, cc.tc.inc], np.float32))
        np.savez_compressed(path, **extra, q=np.array(self.q), cap=np.array(self.cap), flag=np.array(self.flag), ctrl=np.array(self.ctrl),
                            qfrc_actuator=np.array(self.tau), plan=np.str_(json.dumps(self.plans)), events=np.str_(json.dumps(self.events)), ply=np.array(self.plyarr, np.int32),
                            aborted=np.str_(json.dumps([{k: v for k, v in a.items() if k != 'q'} for a in self.aborted])),
                            aborted_q=(np.concatenate([a['q'] for a in self.aborted]) if self.aborted else np.zeros((0, 1), np.float32)), frame_period_s=np.float32(self.every * self.w.srv.dt), meta=np.frombuffer(pickle.dumps(self.meta), np.uint8))


def _render_chunk(args):
    path, idx, out, cam, size, inset, crf, fps, hq, interp, encoder, small_text, arm_colors, caption = args
    import pickle

    from . import scene
    z = np.load(path, allow_pickle=False)
    meta = pickle.loads(z["meta"].tobytes())
    model, _ = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
    if hq:                                    # 8x MSAA, big shadow map, off-screen buffer as large as the frame
        model.vis.global_.offwidth = max(model.vis.global_.offwidth, size[0])
        model.vis.global_.offheight = max(model.vis.global_.offheight, size[1])
        model.vis.quality.offsamples = 8
        model.vis.quality.shadowsize = int(os.environ.get("IK_SHADOW", "8192"))      # IK_SHADOW=4096: smaller VRAM (demo videos)
    d = mujoco.MjData(model)

    class _W:
        pass
    w = _W()
    w.m, w.d, w.clock = model, d, type("C", (), {"hooks": []})()
    rec = Recorder(w, out, cam=cam, size=size, fps=fps, every=1, inset=inset, crf=crf, encoder=encoder,
               small_text=small_text, arm_colors=arm_colors)
    Q, CAP = z["q"], z["cap"]
    CLK = z["clk"] if "clk" in z.files else None
    n = len(Q)
    for i in idx:
        for k in range(interp):                 # linear qpos interpolation between trace frames (smooth 25 fps from 12.5 Hz traces)
            tt = k / interp
            d.qpos[:] = Q[i] if (k == 0 or i + 1 >= n) else (1 - tt) * Q[i] + tt * Q[i + 1]
            mujoco.mj_forward(model, d)
            rec.caption = caption if caption is not None else str(CAP[i])
            rec.clk_row = None if CLK is None else CLK[i]
            rec.frame()
    rec.close()
    return out


def lapse_indices(flags, step_normal=5.0, step_special=1.5):
    """Frame indices for a time-lapse: advance `step_normal` trace frames per output frame, `step_special` on flagged frames."""
    out, p = [], 0.0
    while p < len(flags):
        i = int(p)
        out.append(i)
        p += step_special if flags[i] else step_normal
    return out


def render_trace(path, out, cam="threeq", size=(1920, 1080), inset="overhead", workers=4, crf=18, indices=None, fps=25, hq=True, interp=1, encoder=None,
                 small_text=True, arm_colors=armcolors.DEFAULT, audio=False, music=False, effects=False, caption=None):
    """Render a Trace .npz to an H.264 mp4 using `workers` processes (frame ranges) and concatenate.
    `indices`: frames to render (time-lapse), default all. Defaults: small caption band (`small_text`), pearl/graphite arms (`arm_colors`, None = stock),
    soundtrack (`audio`; `music` = faint Chopin guitar bed, `effects` = event-driven sound effects; see ik_chess/audio/CREDITS.md)."""
    import tempfile
    n = len(np.load(path)["q"])
    idx = np.arange(n) if indices is None else np.asarray(indices)
    import shutil
    tmp = tempfile.mkdtemp()
    try:
        silent = os.path.join(tmp, "silent.mp4") if audio else out
        _render_parallel_tmp(tmp, idx, path, workers, cam, size, inset, crf, fps, hq, interp, silent, encoder or os.environ.get("IK_ENCODER", "libx264"),
                             small_text, arm_colors, caption)
        if audio:
            from .audio import mix
            mix.add_audio(silent, mix.soundtrack(path, idx, interp, fps, music=music, effects=effects), out)
        return out
    finally:
        shutil.rmtree(tmp, ignore_errors=True)       # /tmp is RAM: never leave the chunk parts behind


def _render_parallel_tmp(tmp, idx, path, workers, cam, size, inset, crf, fps, hq, interp, out, encoder, small_text=True, arm_colors=armcolors.DEFAULT, caption=None):
    import concurrent.futures as cf
    import os
    k = max(1, workers)
    chunks = [c for c in np.array_split(idx, k) if len(c)]
    jobs = [(path, [int(i) for i in c], os.path.join(tmp, f"p{j}.mp4"), cam, size, inset, crf, fps, hq, interp, encoder, small_text, arm_colors, caption) for j, c in enumerate(chunks)]
    with cf.ProcessPoolExecutor(max_workers=k) as ex:
        parts = list(ex.map(_render_chunk, jobs))
    lst = os.path.join(tmp, "list.txt")
    open(lst, "w").write("".join(f"file '{p}'\n" for p in parts))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", out], check=True)
    for p in parts:
        os.remove(p)
