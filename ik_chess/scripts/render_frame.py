"""One 1080p frame of a trace with the full look (no audio): MUJOCO_GL=egl python scripts/render_frame.py TRACE.npz OUT.png FRAME [--caption "a\\nb"]"""
import argparse, os, subprocess, tempfile
import numpy as np
from ik_chess.record import render_trace
ap = argparse.ArgumentParser()
ap.add_argument("trace"); ap.add_argument("out"); ap.add_argument("frame", type=int); ap.add_argument("--caption", default=None)
a = ap.parse_args()
d = tempfile.mkdtemp(dir=os.path.expanduser("~/.cache/claude-scratch/video"))
try:
    mp4 = os.path.join(d, "f.mp4")
    render_trace(a.trace, mp4, workers=1, indices=np.array([a.frame]), fps=1, audio=False, caption=None if a.caption is None else a.caption.replace("\\n", "\n"))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", mp4, "-frames:v", "1", a.out], check=True)
finally:
    import shutil; shutil.rmtree(d, ignore_errors=True)
