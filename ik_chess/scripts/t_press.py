"""Clock press check for every arm preset and both robots. python t_press.py [arm...]  (default: short extended long)"""
import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.geometry import layout_for, default_square
for arm in (sys.argv[1:] or ["short", "extended", "long"]):
    L = layout_for(default_square(arm), arm, two_robots=True)
    for k in (0, 1):
        w = SimWorld(L, seed=3, arm=arm); w.setup(chess.Board()); w.reset_arms()
        mo = Skills(w, k)
        white = L.robot_white[k]; who = "w" if white else "b"
        try:
            mo.press(L.button_xy(white), who); mo.go_home(); mo.flush()
            res = "OK"
        except Exception as e:
            res = f"FAIL {e}"
        other = "b" if white else "w"
        print(f"{arm:9s} robot {k} ({'white' if white else 'black'}) presses {who}: {res}; depth {mo.max_btn[who]*1000:.1f} mm of {L.button_travel*1000:.0f}; other button {mo.max_btn[other]*1000:.1f} mm", flush=True)
