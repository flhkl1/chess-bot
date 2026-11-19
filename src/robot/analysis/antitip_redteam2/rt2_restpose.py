"""Rest pose wrench samples (compact rest pose q = [-110, 14, 87, -83] deg, gravity + spring + 30 N pushes at TCP / elbow / wrist / highest body),
recomputed with the design agent's MuJoCo arm (exported anti-tip branch in ~/.cache/claude-scratch/hw-rt2/at).  Writes rest_wrench.npz."""
import sys, os
AT = os.path.expanduser("~/.cache/claude-scratch/hw-rt2/at/src/robot/analysis/structural")
sys.path.insert(0, AT)
import numpy as np, stability_whole as sw
from antitip_data import EXT
a = sw.Arm(0.06, ext=EXT)
q = np.radians([-110.0, 14.0, 87.0, -83.0])
F0, M0, tau, tcp = a.eval(q); d, m = a.d, a.m
pts = {"TCP": tcp, "elbow": d.xanchor[m.body_jntadr[m.body("lower_arm").id]].copy(), "wrist": d.xanchor[m.body_jntadr[m.body("wrist").id]].copy()}
top = max((d.xpos[m.body(b).id] for b in ("upper_arm", "lower_arm", "wrist", "gripper")), key=lambda p: p[2]); pts["top"] = top.copy()
U = np.array([[np.cos(t), np.sin(t), 0.0] for t in np.radians(np.arange(0, 360, 10))] + [[0, 0, 1.0], [0, 0, -1.0]])
Fs, Ms = [F0], [M0]
for k, p in pts.items():
    for u in U:
        f = 30.0 * u; Fs.append(F0 + f); Ms.append(M0 + np.cross(p - a.O, f))
np.savez(os.path.expanduser("~/.cache/claude-scratch/hw-rt2/rest_wrench.npz"), F=np.array(Fs), M=np.array(Ms), O=a.O)
print("O", a.O, "static F", F0, "M", M0, "max Mxy", np.hypot(*np.array(Ms)[:, :2].T).max(), "pts z (m)", {k: round(float(v[2]), 3) for k, v in pts.items()})
