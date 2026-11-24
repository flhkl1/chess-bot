"""Replace a video's audio with a real-recording music bed at the track's own level (no video re-encode).
usage: python scripts/remux_music.py VIDEO OUT MUSIC [MUSIC ...] [--lufs -15] [--peak -1.5]
The bed is normalised to --lufs; if its true peak then exceeds --peak (dBTP) the whole bed is scaled down (a gain, no limiter). Fade-out at the end."""
import argparse, os, shutil, subprocess, tempfile

import numpy as np
from scipy.io import wavfile

from ik_chess.audio import mix, music, sfx

ap = argparse.ArgumentParser()
ap.add_argument("video"); ap.add_argument("out"); ap.add_argument("music", nargs="+")
ap.add_argument("--lufs", type=float, default=-15.0); ap.add_argument("--peak", type=float, default=-1.5)
a = ap.parse_args()
dur = float(subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=duration", "-of", "csv=p=0", a.video], capture_output=True, text=True, check=True).stdout)
m = music.bed_from_files(a.music, dur, lufs=a.lufs)
tp = mix.true_peak_dbtp(m)
if tp > a.peak:
    m = m * np.float32(10 ** ((a.peak - tp) / 20))
print(f"bed: {music.lufs(m):.1f} LUFS, true peak {mix.true_peak_dbtp(m):.2f} dBTP (before the peak gain: {tp:.2f})")
tmp = tempfile.mkdtemp(dir=os.path.expanduser("~/.cache/claude-scratch/video"))
try:
    wav = os.path.join(tmp, "a.wav"); wavfile.write(wav, sfx.SR, m.astype(np.float32))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", a.video, "-i", wav, "-map", "0:v", "-map", "1:a", "-c:v", "copy", "-c:a", "aac", "-b:a", "256k", "-shortest", a.out], check=True)
finally:
    shutil.rmtree(tmp, ignore_errors=True)
