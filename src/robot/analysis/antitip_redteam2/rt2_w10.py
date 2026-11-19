"""Extra wrench sets for the red team, with the design agent's MuJoCo arm (anti-tip branch exported to ~/.cache/claude-scratch/hw-rt2/at):
  human 10 N touch (servo-limited: min(10 N, stall force)), the same poses/directions as the stored human-30 N set;
  human 30 N UNLIMITED (the person pushes the TCP with a full 30 N, joint-stop / back-drive limited rather than servo-limited: the stored set caps the force at the servo stall, median 9 N);
  working-set masks at TCP height <= 0.25 / 0.30 / 0.35 m.   Writes ~/.cache/claude-scratch/hw-rt2/rt2_w.npz"""
import sys, os
AT = os.path.expanduser("~/.cache/claude-scratch/hw-rt2/at/src/robot/analysis/structural")
sys.path.insert(0, AT)
import numpy as np, stability_whole as sw
from antitip_data import EXT
A = np.load("/tmp/claude-1000/structural/antitip_u140_f150.npz", allow_pickle=True)
a = sw.Arm(0.06, ext=EXT)
info = A["fol_human30_info"]; s = A["fol_human30_s"]; tcp = A["fol_human30_tcp"]
q = info[:, :4]; u = info[:, 4:7]
uq, inv = np.unique(np.round(q, 4), axis=0, return_inverse=True); inv = inv.ravel()
F0 = np.zeros((len(uq), 3)); M0 = np.zeros((len(uq), 3)); P = np.zeros((len(uq), 3))
for i, qq in enumerate(uq):
    F0[i], M0[i], _, P[i] = a.eval(qq)
print("unique poses", len(uq), "static F0 z range", F0[:, 2].min(), F0[:, 2].max())
def build(f):
    Fv = f[:, None] * u
    return F0[inv] + Fv, M0[inv] + np.cross(P[inv] - a.O, Fv)
F10, M10 = build(np.minimum(10.0, s))
F30u, M30u = build(np.full(len(s), 30.0))
out = dict(F10=F10, M10=M10, F30u=F30u, M30u=M30u, tcpz=tcp[:, 2], s=s, cls=A["fol_human30_cls"], Pz=P[inv][:, 2], Prad=np.hypot(P[inv][:, 0] - a.O[0], P[inv][:, 1] - a.O[1]))
# check: reproduces stored human30 at s
Fc, Mc = build(s); print("check vs stored human30 F:", np.abs(Fc - A["fol_human30_F"]).max(), " M:", np.abs(Mc - A["fol_human30_M"]).max())
np.savez_compressed(os.path.expanduser("~/.cache/claude-scratch/hw-rt2/rt2_w.npz"), **out)
for nm, (F, M) in dict(h10=(F10, M10), h30lim=(A["fol_human30_F"], A["fol_human30_M"]), h30unl=(F30u, M30u)).items():
    for z in (0.25, 0.30, 0.35, 9):
        mk = tcp[:, 2] <= z
        print(nm, "ws z<=", z, "n", mk.sum(), "max Mxy N.m", round(float(np.hypot(M[mk, 0], M[mk, 1]).max()), 1))
