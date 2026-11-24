"""Faint guitar bed: public-domain Chopin (Mutopia MIDI, see CREDITS.md) arranged for guitar and played by Karplus-Strong plucked strings.

    python -m ik_chess.audio.music build      # render every track into the cache (CPU, a few minutes; run through dibs)
    bed(duration_s)                           # float32 (n, 2) at 48 kHz: playlist cycled with equal-power crossfades, -35 LUFS

Arrangement: the piano MIDI is folded into guitar range (E2-D6), chords are thinned to <=4 strings (lowest, highest, two inner) and
strummed bottom-to-top over ~10 ms, with small timing jitter. Notes are pre-rendered once per pitch (two round-robin variants)."""
from __future__ import annotations

import json
import os
import re
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.io import wavfile

HERE = Path(__file__).parent
MIDI = HERE / "midi"
CACHE = Path(os.environ.get("IK_AUDIO_CACHE", Path.home() / ".cache" / "ik_chess_audio"))
SR = 48000
KS_OVER = 4
TARGET_LUFS = -35.0
MAX_TRACK_S = 240.0
XFADE_S = 5.0
PLAYLIST = ["Chop-28-4", "w10-h-moll-cfi", "Chop-28-7", "chopin-op-25-01", "Chop-28-15", "TroisNouvellesEtudes_Chopin_n1",
            "Chop-28-20", "chopin_prelude_op45", "Chop-28-6", "chopin-op-10-09-wfi"]


# ---- minimal standard MIDI file reader ----------------------------------------------------------------------------------------------

def read_midi(path):
    """-> list of (t_on, t_off, pitch, velocity) in seconds (tempo map honoured, drum channel ignored)."""
    b = Path(path).read_bytes()
    assert b[:4] == b"MThd"
    _fmt, ntrk, div = struct.unpack(">HHH", b[8:14])
    pos, tempos, raw = 14, [(0, 500000)], []
    for _ in range(ntrk):
        assert b[pos:pos + 4] == b"MTrk"
        ln = struct.unpack(">I", b[pos + 4:pos + 8])[0]
        i, end, tick, run, on = pos + 8, pos + 8 + ln, 0, 0, {}
        pos = end
        while i < end:
            v = 0
            while True:
                c = b[i]; i += 1
                v = (v << 7) | (c & 0x7F)
                if not c & 0x80:
                    break
            tick += v
            s = b[i]
            if s == 0xFF:
                ty, ln2 = b[i + 1], b[i + 2]
                if ty == 0x51:
                    tempos.append((tick, int.from_bytes(b[i + 3:i + 6], "big")))
                i += 3 + ln2
                continue
            if s in (0xF0, 0xF7):
                ln2 = b[i + 1]; i += 2 + ln2
                continue
            if s & 0x80:
                run = s; i += 1
            st = run
            n = 1 if (st & 0xF0) in (0xC0, 0xD0) else 2
            d = b[i:i + n]; i += n
            if (st & 0xF0) in (0x80, 0x90) and (st & 0x0F) != 9:
                k = (st & 0xF0 == 0x90 and d[1] > 0)
                key = (st & 0x0F, d[0])
                if k:
                    on[key] = (tick, d[1])
                elif key in on:
                    t0, vel = on.pop(key)
                    raw.append((t0, tick, d[0], vel))
    tempos = sorted(set(tempos))
    tk = np.array([t for t, _ in tempos], float)
    sec = np.concatenate([[0], np.cumsum(np.diff(tk) * np.array([u for _, u in tempos[:-1]]) / 1e6 / div)])
    def to_s(t):
        j = max(0, np.searchsorted(tk, t, "right") - 1)
        return sec[j] + (t - tk[j]) * tempos[j][1] / 1e6 / div
    return sorted((to_s(a), to_s(b2), p, v) for a, b2, p, v in raw)


def arrange(notes, seed=0):
    """Piano notes -> guitar notes (t, dur, pitch, amp)."""
    rng = np.random.default_rng(seed)
    groups, out = [], []
    for n in notes:
        if groups and n[0] - groups[-1][0][0] < 0.03:
            groups[-1].append(n)
        else:
            groups.append([n])
    for g in groups:
        g = sorted(g, key=lambda n: n[2])
        if len(g) > 4:
            mid = g[1:-1]
            g = [g[0]] + [mid[len(mid) // 3], mid[2 * len(mid) // 3]] + [g[-1]]
        for k, (a, b, p, v) in enumerate(g):
            while p > 86:
                p -= 12
            while p < 40:
                p += 12
            out.append((a + 0.010 * k + rng.normal(0, 0.004), b - a, p, (v / 127.0) ** 0.9))
    return out


# ---- Karplus-Strong string ------------------------------------------------------------------------------------------------------------

def ks_note(pitch, variant, ring=4.0):
    """One plucked nylon string at 48 kHz, `ring` seconds. Block-vectorised KS at 4x oversampling (keeps tuning within ~6 cents)."""
    f = 440.0 * 2 ** ((pitch - 69) / 12)
    fs = SR * KS_OVER
    N = int(round(fs / f - 0.5))
    rng = np.random.default_rng(pitch * 7 + variant)
    T60 = float(np.clip(3.2 * (110.0 / f) ** 0.4, 0.8, 3.6))
    c = 0.5 * 10 ** (-3 * (N / fs) / T60)
    L = int(ring * fs)
    y = np.zeros(L + N + 2)
    x = rng.standard_normal(N)
    x = signal.lfilter([1 - 0.55], [1, -0.55], x)                  # mellow nylon pluck
    x -= x.mean()
    d = max(1, int(0.18 * N))
    x = x - np.concatenate([np.zeros(d), x[:-d]])                  # pick-position comb
    y[1:N + 1] = x / np.abs(x).max()
    for s in range(N + 1, L, N):                                   # y[n] = c (y[n-N] + y[n-N-1])
        e = min(s + N, L + 1)
        m = e - s
        y[s:e] = c * (y[s - N:s - N + m] + y[s - N - 1:s - N - 1 + m])
    y = signal.resample_poly(y[1:L + 1], 1, KS_OVER)
    y = signal.sosfilt(signal.butter(1, 70 / (SR / 2), "highpass", output="sos"), y)
    return (y / (np.abs(y).max() + 1e-9)).astype(np.float32)


def _ir(seed):
    rng = np.random.default_rng(100 + seed)
    n = int(1.4 * SR)
    t = np.arange(n) / SR
    tail = rng.standard_normal(n) * np.exp(-t / 0.30)
    tail = signal.sosfilt(signal.butter(2, 3500, "lowpass", fs=SR, output="sos"), tail)
    body = sum(a * np.sin(2 * np.pi * f * t) * np.exp(-t / tau) for f, a, tau in ((98, 1.0, 0.05), (205, 0.6, 0.04), (390, 0.3, 0.02)))
    ir = np.zeros(n)
    ir[0] = 1.0
    return ir, 0.35 * tail / np.abs(tail).max() * 0.4 + 0.06 * body / np.abs(body).max()


def render_track(name):
    """MIDI -> stereo float32 array at 48 kHz (unnormalised)."""
    notes = arrange(read_midi(MIDI / f"{name}.mid"))
    notes = [n for n in notes if n[0] < MAX_TRACK_S]
    total = min(MAX_TRACK_S, max(a + d for a, d, _, _ in notes) + 2.0) if notes else 1.0
    n_total = int(total * SR) + 5 * SR
    dry = np.zeros(n_total, np.float32)
    cache = {}
    for a, d, p, amp in notes:
        key = (p, int(a * 1000) % 2)
        w = cache.get(key)
        if w is None:
            w = cache[key] = ks_note(p, key[1])
        keep = int(min(len(w), (d + 0.9) * SR))             # let it ring a little past the written length, then damp
        seg = w[:keep].copy()
        fade = min(len(seg), int(0.5 * SR))
        seg[-fade:] *= np.linspace(1, 0, fade)
        i = max(0, int(a * SR))
        dry[i:i + len(seg)] += seg[:n_total - i] * amp * 0.25
    out = []
    for ch in range(2):                                      # body resonance + short stereo room, decorrelated per channel
        wet = _ir(ch)[1]
        out.append(dry + signal.fftconvolve(dry, wet, "full")[:n_total].astype(np.float32))
    st = np.stack(out, 1)[:int(total * SR)]
    fi, fo = int(0.05 * SR), int(1.5 * SR)
    st[:fi] *= np.linspace(0, 1, fi)[:, None]
    st[-fo:] *= np.linspace(1, 0, fo)[:, None]
    return st


def lufs(x):
    """Integrated loudness (BS.1770 via ffmpeg ebur128) of a float (n, 2) array at 48 kHz."""
    r = subprocess.run(["ffmpeg", "-hide_banner", "-nostats", "-f", "f32le", "-ar", str(SR), "-ac", "2", "-i", "-", "-af", "ebur128", "-f", "null", "-"],
                       input=np.ascontiguousarray(x, np.float32).tobytes(), capture_output=True)
    m = re.findall(r"I:\s+(-?[\d.]+) LUFS", r.stderr.decode())
    return float(m[-1])


def build(names=None, force=False):
    CACHE.mkdir(parents=True, exist_ok=True)
    info = {}
    for nm in names or PLAYLIST:
        f = CACHE / f"{nm}.wav"
        if f.exists() and not force:
            continue
        x = render_track(nm)
        g = 10 ** ((TARGET_LUFS - lufs(x)) / 20)
        wavfile.write(f, SR, (x * g).astype(np.float32))
        info[nm] = dict(seconds=round(len(x) / SR, 1), gain_db=round(20 * np.log10(g), 2), peak_dbfs=round(20 * np.log10(np.abs(x * g).max()), 1))
        print(nm, info[nm], flush=True)
    return info


def bed(duration, start_track=0):
    """Float32 (n, 2) music bed of `duration` s: tracks cycled in PLAYLIST order, equal-power crossfades, 2 s fade-in, 3 s fade-out."""
    build()
    n = int(duration * SR)
    out = np.zeros((n + 1, 2), np.float32)
    pos, k, xf = 0, start_track, int(XFADE_S * SR)
    while pos < n:
        sr, x = wavfile.read(CACHE / f"{PLAYLIST[k % len(PLAYLIST)]}.wav")
        x = x.copy()
        if pos > 0:
            x[:xf] *= np.sin(np.linspace(0, np.pi / 2, xf))[:, None]
        x[-xf:] *= np.cos(np.linspace(0, np.pi / 2, xf))[:, None]
        m = min(len(x), n + 1 - pos)
        out[pos:pos + m] += x[:m]
        pos += len(x) - xf
        k += 1
    out = out[:n]
    fi, fo = min(n, 2 * SR), min(n, 3 * SR)
    out[:fi] *= np.linspace(0, 1, fi)[:, None]
    out[-fo:] *= np.linspace(1, 0, fo)[:, None]
    return out


def _decode(path):
    """Any audio file -> float32 (n, 2) at 48 kHz via ffmpeg."""
    r = subprocess.run(["ffmpeg", "-v", "error", "-i", str(path), "-f", "f32le", "-ar", str(SR), "-ac", "2", "-"], capture_output=True, check=True)
    return np.frombuffer(r.stdout, np.float32).reshape(-1, 2).copy()


def bed_from_files(paths, duration, lufs=-22.0, xfade=5.0, fade_in=2.0, fade_out=3.0):
    """Music bed from real recordings (licensed files listed in audio/CREDITS.md): each file is normalised to `lufs`, the list is cycled with
    equal-power crossfades of `xfade` s, no abrupt loops; `fade_in` / `fade_out` at the ends. A file that is longer than the video just plays."""
    n = int(duration * SR)
    out = np.zeros((n + 1, 2), np.float32)
    xf = int(xfade * SR)
    pos, k = 0, 0
    tracks = []
    for p in paths:
        x = _decode(p)
        tracks.append(x * np.float32(10 ** ((lufs - lufs_of(x)) / 20)))
    while pos < n:
        x = tracks[k % len(tracks)].copy()
        m = min(xf, len(x) // 3)
        if pos > 0:
            x[:m] *= np.sin(np.linspace(0, np.pi / 2, m))[:, None]
        if pos + len(x) < n:                      # more music follows: crossfade out; otherwise the track simply ends (faded below)
            x[-m:] *= np.cos(np.linspace(0, np.pi / 2, m))[:, None]
        e = min(len(x), n + 1 - pos)
        out[pos:pos + e] += x[:e]
        pos += len(x) - m
        k += 1
    out = out[:n]
    fi = min(n, int(fade_in * SR))
    out[:fi] *= np.linspace(0, 1, fi)[:, None]
    end = min(n, max(len(tracks[0]), 1) if len(tracks) == 1 and len(tracks[0]) < n else n)   # a single short track fades out where it ends
    fo = min(end, int(fade_out * SR))
    out[end - fo:end] *= np.linspace(1, 0, fo)[:, None]
    out[end:] = 0
    return out


lufs_of = lufs


if __name__ == "__main__":
    if sys.argv[1:2] == ["build"]:
        print(json.dumps(build(force="--force" in sys.argv), indent=1))
