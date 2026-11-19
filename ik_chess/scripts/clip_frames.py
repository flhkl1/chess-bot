"""python clip_frames.py TRACE.npz OUT.mp4 START END STEP [cam]  -> small preview clip of a frame range (osmesa ok)"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.record import render_trace
cam = sys.argv[6] if len(sys.argv) > 6 else "threeq"
render_trace(sys.argv[1], sys.argv[2], cam=cam, size=(960, 540), workers=1, hq=False, indices=np.arange(int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5])), fps=10)
