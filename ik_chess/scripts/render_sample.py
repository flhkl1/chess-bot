"""Render a 60 s sample (default: trace frames 3179..3929, a capture + two j'adoubes + clock presses of az_full) with the full soundtrack.
usage: MUJOCO_GL=osmesa python scripts/render_sample.py TRACE.npz OUT.mp4 [F0 F1] [workers]"""
import sys

import numpy as np

from ik_chess.record import render_trace

trace, out = sys.argv[1], sys.argv[2]
f0, f1 = (int(sys.argv[3]), int(sys.argv[4])) if len(sys.argv) > 4 else (3179, 3929)
workers = int(sys.argv[5]) if len(sys.argv) > 5 else 3
render_trace(trace, out, workers=workers, indices=np.arange(f0, f1), fps=25, interp=2)
