import sys, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
w = SimWorld(seed=3, offset_frac=0.25)
q, *_ = w.kin.solve([0.0, 0.17, 0.15], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
w.srv.set_pose(np.append(q, 0.6))
mo = Skills(w, log=print)
who = sys.argv[1]
orig = mo._go
def go(qs, sp=None):
    orig(qs, sp)
    print('tcp z %.4f depth %.1f mm' % (mo.tcp_z(), w.button_depth(who) * 1000))
mo._go = go
try: mo.press(w.L.button_xy(who == 'w'), who); print('pressed', w.pressed)
except Exception as e: print('ERR', e)
print('btn top', w.L.button_top)
