"""Procedural sound effects (numpy only; no samples) and the trace-event -> video-time mapping.

Event times: a trace frame f is `frame_period_s` (0.08 s) of simulation time. In a render with output frame positions `idx`
(trace frames rendered, in order), `interp` output frames per trace frame and `fps`, trace frame f appears at video time
`searchsorted(idx, f) * interp / fps`. So the same code is right for normal speed (interp 2, fps 25), a 2x speed-up (interp 1,
fps 25) and time-lapses (sparse idx); events outside the rendered range are dropped."""
from __future__ import annotations

import json

import numpy as np
from scipy import signal

SR = 48000
SFX_PEAK_DB = -8.0          # loudest effect peak, dBFS
SIZE = {"P": 0, "N": 1, "B": 1, "R": 2, "Q": 3, "K": 3}      # piece size class -> pitch / weight


def _env(n, tau):
    return np.exp(-np.arange(n) / (tau * SR))


def _bp(x, lo, hi, order=2):
    return signal.sosfilt(signal.butter(order, [lo, hi], "bandpass", fs=SR, output="sos"), x)


def _lp(x, fc, order=2):
    return signal.sosfilt(signal.butter(order, fc, "lowpass", fs=SR, output="sos"), x)


def clack(size=0, rng=None):
    """Wooden piece set down on the board: damped bar modes + board thud + a 2 ms transient; bigger pieces = lower, longer, louder."""
    rng = rng or np.random.default_rng(0)
    f0 = [2300, 1850, 1500, 1200][size] * rng.uniform(0.97, 1.03)
    n = int(0.16 * SR)
    t = np.arange(n) / SR
    y = np.zeros(n)
    for r, a, tau in ((1.0, 1.0, 0.018 + 0.006 * size), (2.76, 0.45, 0.010), (5.40, 0.2, 0.006)):
        y += a * np.sin(2 * np.pi * f0 * r * t + rng.uniform(0, 6.28)) * _env(n, tau)
    y += (0.9 + 0.15 * size) * np.sin(2 * np.pi * 260 * t) * _env(n, 0.022 + 0.01 * size)            # board body
    y += 0.7 * _lp(rng.standard_normal(n), 6000) * _env(n, 0.0025)                                   # contact tick
    return y * (0.55 + 0.15 * size)


def lift(rng=None):
    """Soft lift: a short, dull felt-and-wood friction rustle."""
    rng = rng or np.random.default_rng(1)
    n = int(0.07 * SR)
    y = _bp(rng.standard_normal(n), 500, 2500) * np.hanning(n) ** 1.5
    return y * 0.25 / max(np.abs(y).max(), 1e-9)


def tray_drop(size=0, rng=None):
    """Capture dropped on felt: a dull thud, no ring."""
    rng = rng or np.random.default_rng(2)
    n = int(0.12 * SR)
    t = np.arange(n) / SR
    y = np.sin(2 * np.pi * (170 - 18 * size) * t) * _env(n, 0.030) + 0.5 * _lp(rng.standard_normal(n), 1400) * _env(n, 0.012)
    y += 0.25 * clack(size, rng)[:n] * 0.5
    return y * 0.5


def clock_press(rng=None):
    """Crisp plastic chess-clock button: a hard down-click and a lighter release click ~110 ms later."""
    rng = rng or np.random.default_rng(3)
    n = int(0.25 * SR)
    t = np.arange(n) / SR

    def click(a, f):
        m = int(0.03 * SR)
        tt = t[:m]
        c = _bp(rng.standard_normal(m), 2500, 9000) * _env(m, 0.0018) + 0.7 * np.sin(2 * np.pi * f * tt) * _env(m, 0.004)
        return a * c
    y = np.zeros(n)
    c1, c2 = click(1.0, 3300), click(0.55, 4100)
    y[:len(c1)] += c1
    k = int(0.11 * SR)
    y[k:k + len(c2)] += c2
    return y * 0.8


def chime(rng=None):
    """j'adoube announcement: two soft bell partials, E6 + B6."""
    n = int(1.2 * SR)
    t = np.arange(n) / SR
    y = np.sin(2 * np.pi * 1318.5 * t) * _env(n, 0.35) + 0.5 * np.sin(2 * np.pi * 1975.5 * t) * _env(n, 0.25) + 0.12 * np.sin(2 * np.pi * 3951 * t) * _env(n, 0.08)
    y *= np.minimum(1, t / 0.004)
    return y * 0.32


def no_cue(rng=None):
    """Illegal-move head shake: a soft two-note 'uh-uh' falling minor third, matching the shake cadence."""
    out = np.zeros(int(0.55 * SR))
    for k, (f, t0) in enumerate(((330.0, 0.0), (262.0, 0.24))):
        n = int(0.17 * SR)
        t = np.arange(n) / SR
        ph = 2 * np.pi * f * t
        y = (np.sin(ph) + 0.35 * np.sin(2 * ph) + 0.15 * np.sin(3 * ph)) * np.minimum(1, t / 0.008) * np.exp(-t / 0.09)
        i = int(t0 * SR)
        out[i:i + n] += 0.5 * y
    return out


# ---- events -> video time -------------------------------------------------------------------------------------------------------------

def video_time(frame, idx, interp, fps):
    """Video time (s) of trace frame `frame` for the rendered frame list `idx`, or None if outside the render."""
    idx = np.asarray(idx)
    if frame < idx[0] or frame > idx[-1]:
        return None
    return float(np.searchsorted(idx, frame)) * interp / fps


def build_cues(events, idx, interp, fps, period_s=0.08):
    """-> list of (video_time_s, kind, size_class, arm). kinds: lift, clack, tray, press, chime, no."""
    cues = []
    for e in events:
        f, ty = e["frame"], e["type"]
        piece = e.get("piece") or ""
        sz = SIZE.get(piece.split("_")[1], 1) if piece.count("_") >= 2 else 1
        kind, df = None, 0
        if ty == "grasp":
            kind, df = "lift", 3                # the piece leaves the square a few frames after the jaws close
        elif ty == "release":
            kind = "tray" if str(e.get("sq", "")).startswith("tray") else "clack"
        elif ty == "press":
            kind = "press"
        elif ty == "announce":
            kind = "chime"
        elif ty == "gesture_start":
            kind = "no"
        if kind is None:
            continue
        t = video_time(f + df, idx, interp, fps)
        if t is not None:
            cues.append((t, kind, sz, int(e.get("arm", 0))))
    return sorted(cues)


def whir_track(ctrl, idx, interp, fps, dur):
    """Per-arm joint speed envelope (0..1) on the audio sample grid, from the 12-dim ctrl trace (6 joints per arm)."""
    idx = np.asarray(idx)
    c = np.asarray(ctrl, np.float64)
    spd = np.zeros((len(c), 2))
    for a in range(2):
        d = np.abs(np.diff(c[:, 6 * a:6 * a + 5], axis=0, prepend=c[:1, 6 * a:6 * a + 5])).sum(1) / 0.08        # rad/s, 5 joints
        spd[:, a] = d
    tv = np.arange(len(idx)) * interp / fps
    ts = np.arange(int(dur * SR)) / SR
    out = np.zeros((len(ts), 2))
    for a in range(2):
        s = np.clip(spd[idx, a] / 2.0, 0, 1)                                  # ~2 rad/s summed = full
        out[:, a] = _lp(np.interp(ts, tv, s), 12, 1)
    return out


def render_sfx(events, ctrl, idx, interp, fps, dur, whir=True, seed=0):
    """-> float32 (n, 2) stereo effects bed of `dur` seconds, peak SFX_PEAK_DB."""
    n = int(dur * SR) + SR
    out = np.zeros((n, 2))
    rng = np.random.default_rng(seed)
    for t, kind, sz, arm in build_cues(events, idx, interp, fps):
        r = np.random.default_rng(int(t * 1000) + sum(map(ord, kind)) + seed)
        y = {"lift": lambda: lift(r), "clack": lambda: clack(sz, r), "tray": lambda: tray_drop(sz, r),
             "press": lambda: clock_press(r), "chime": lambda: chime(r), "no": lambda: no_cue(r)}[kind]()
        pan = 0.5 + (0.22 if arm == 1 else -0.22)                    # robot 1 (White) right of centre, robot 0 (Black) left
        i = int(t * SR)
        out[i:i + len(y), 0] += y * np.cos(pan * np.pi / 2)
        out[i:i + len(y), 1] += y * np.sin(pan * np.pi / 2)
    peak = np.abs(out).max()
    if peak > 0:
        out *= 10 ** (SFX_PEAK_DB / 20) / peak
    if whir and ctrl is not None and len(ctrl):
        env = whir_track(ctrl, idx, interp, fps, dur + 1)[:n]
        m = len(env)
        for a in range(2):
            ph = 2 * np.pi * np.cumsum(150 + 260 * env[:, a]) / SR
            w = (np.sin(ph) + 0.5 * np.sin(2 * ph)) * 0.6 + 0.4 * _bp(rng.standard_normal(m), 600, 2200)
            w *= env[:, a] ** 1.3 * 10 ** (-38 / 20)                      # very subtle: <= -38 dBFS
            pan = 0.5 + (0.22 if a == 1 else -0.22)
            out[:m, 0] += w * np.cos(pan * np.pi / 2)
            out[:m, 1] += w * np.sin(pan * np.pi / 2)
    return out[:int(dur * SR)].astype(np.float32)
