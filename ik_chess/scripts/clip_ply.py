"""1080p clip of one ply of a trace: python clip_ply.py TRACE.npz PLY OUT.mp4  (run with MUJOCO_GL=egl through dibs: --cpus 4 --mem 6G --vram 7G)"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.record import render_trace
npz, ply, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
idx = np.flatnonzero(np.load(npz)["ply"] == ply)
render_trace(npz, out, size=(1920, 1080), workers=int(__import__("os").environ.get("CLIP_WORKERS", "4")), crf=18, indices=idx, fps=25, interp=2)
print("wrote", out, len(idx), "frames")
