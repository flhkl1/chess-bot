"""Mix the sound effects and the music bed for a rendered trace and mux them into the (silent) mp4."""
from __future__ import annotations

import json
import os
import subprocess
import tempfile

import numpy as np
from scipy.io import wavfile

from . import sfx

MASTER_DBTP = -1.5          # final master: one gain on the whole mix so its true peak lands here (no limiting, no compression)
MUSIC_GAIN_DB = 0.0          # the bed is already at -35 LUFS (music.TARGET_LUFS); SFX peak at sfx.SFX_PEAK_DB


def true_peak_dbtp(x):
    """True peak (dBTP, ffmpeg ebur128 peak=true) of a float (n, 2) array at 48 kHz."""
    import re
    r = subprocess.run(["ffmpeg", "-hide_banner", "-nostats", "-f", "f32le", "-ar", str(sfx.SR), "-ac", "2", "-i", "-", "-af", "ebur128=peak=true",
                        "-f", "null", "-"], input=np.ascontiguousarray(x, np.float32).tobytes(), capture_output=True)
    return float(re.findall(r"Peak:\s+(-?[\d.]+) dBFS", r.stderr.decode())[-1])


def soundtrack(npz, idx, interp, fps, music=True, effects=True, whir=True, master=True):
    """-> float32 (n, 2) at 48 kHz covering the video (len(idx) * interp / fps seconds)."""
    dur = len(idx) * interp / fps
    n = int(dur * sfx.SR)
    mix = np.zeros((n, 2), np.float32)
    if music:
        from . import music as mu
        mix += mu.bed(dur)[:n] * 10 ** (MUSIC_GAIN_DB / 20)
    if effects:
        z = np.load(npz)
        ev = json.loads(str(z["events"]))
        mix += sfx.render_sfx(ev, z["ctrl"], idx, interp, fps, dur, whir=whir)[:n]
    if master and np.abs(mix).max() > 0:                       # YouTube never turns quiet videos up: one gain, relative balance untouched
        mix = mix * np.float32(10 ** ((MASTER_DBTP - true_peak_dbtp(mix)) / 20))
    return mix


def add_audio(video, mix, out):
    """Mux `mix` (float32 stereo, 48 kHz) into `video` (stream copy for the picture, AAC 192k for the sound)."""
    d = tempfile.mkdtemp(dir=os.path.expanduser("~/.cache/claude-scratch/video") if os.path.isdir(os.path.expanduser("~/.cache/claude-scratch/video")) else None)
    wav = os.path.join(d, "a.wav")
    try:
        wavfile.write(wav, sfx.SR, mix)
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", video, "-i", wav, "-map", "0:v", "-map", "1:a", "-c:v", "copy",
                        "-c:a", "aac", "-b:a", "192k", "-shortest", out], check=True)
    finally:
        import shutil
        shutil.rmtree(d, ignore_errors=True)
