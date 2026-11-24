"""Render a frame window of a trace with the full pipeline (small caption, arm colours, soundtrack).
usage: MUJOCO_GL=egl python scripts/render_clip.py TRACE.npz OUT.mp4 F0 F1 [--caption "line1\\nline2\\nline3"] [--workers 3]
`--caption` replaces the per-frame captions stored in the trace (e.g. a placeholder title)."""
import argparse

import numpy as np

from ik_chess.record import render_trace

ap = argparse.ArgumentParser()
ap.add_argument("trace"); ap.add_argument("out"); ap.add_argument("f0", type=int); ap.add_argument("f1", type=int)
ap.add_argument("--caption", default=None); ap.add_argument("--workers", type=int, default=3)
a = ap.parse_args()
render_trace(a.trace, a.out, workers=a.workers, indices=np.arange(a.f0, a.f1), fps=25, interp=2,
             caption=None if a.caption is None else a.caption.replace("\\n", "\n"))
