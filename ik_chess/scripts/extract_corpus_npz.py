"""Dump a solve corpus (eval_failures.py) and the arm's kinematic constants to .npz for a numba port in a SEPARATE venv (#367 measurement). Forward kinematics as a product of exponentials:
for the 5 hinge joints, world axis and anchor at q = 0, the site position and the jaw / approach axes at q = 0. usage: extract_corpus_npz.py CASE CORPUS.pkl OUT.npz"""
import os, pickle, sys
from pathlib import Path
os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
import numpy as np
case, corpus_f, out = sys.argv[1:4]
sys.argv = [sys.argv[0], case, "/dev/null", "/dev/null"]
src = (ROOT / "ik_chess/scripts/eval_failures.py").read_text().split("w, mos, b, uci = build()")[0]
ns = {"__file__": str(ROOT / "ik_chess/scripts/eval_failures.py")}
exec(compile(src, "head", "exec"), ns)
build, SCL = ns["build"], ns["SCL"]
from ik_chess import arm as A
rec = pickle.load(open(corpus_f, "rb"))["rec"]
w, mos, b, uci = build()
keys = {}
for r in rec:
    keys.setdefault((r[0], round(r[1], 12)), len(keys))
AX, AN, P0, R0, PAN = [], [], [], [], []
maxdiff = 0.0
rng = np.random.default_rng(0)
for (k, rx), i in keys.items():
    kin = w.kins[k]
    if kin.rail is not None:
        kin.set_rail(rx)
    kin.fk(np.zeros(5))
    jid = SCL.joint_ids(kin)
    AX.append([kin.d.xaxis[j].copy() for j in jid]); AN.append([kin.d.xanchor[j].copy() for j in jid])
    p0, R = kin.fk(np.zeros(5))
    P0.append(p0); R0.append(R.copy()); PAN.append(np.asarray(kin.pan_xy, float))
AX, AN, P0, R0, PAN = (np.array(x) for x in (AX, AN, P0, R0, PAN))
def rot(w_, th):
    K = np.array([[0, -w_[2], w_[1]], [w_[2], 0, -w_[0]], [-w_[1], w_[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)
for (k, rx), i in keys.items():          # check the product of exponentials against MuJoCo
    kin = w.kins[k]
    if kin.rail is not None:
        kin.set_rail(rx)
    for _ in range(20):
        q = A.LO + (A.HI - A.LO) * rng.uniform(0, 1, 5)
        p = P0[i].copy(); Rg = R0[i].copy()
        for j in range(4, -1, -1):
            Rj = rot(AX[i][j], q[j]); p = AN[i][j] + Rj @ (p - AN[i][j]); Rg = Rj @ Rg
        pm, Rm = kin.fk(q)
        maxdiff = max(maxdiff, float(np.abs(pm - p).max()), float(np.abs(Rm - Rg).max()))
n = len(rec)
np.savez(out, kin_axes=AX, kin_anchors=AN, kin_p0=P0, kin_R0=R0, kin_pan=PAN, LO=A.LO, HI=A.HI,
         kin_idx=np.array([keys[(r[0], round(r[1], 12))] for r in rec]), p=np.array([r[2] for r in rec]), yaw=np.array([r[3] for r in rec]), tilt=np.array([r[4] for r in rec]),
         q0=np.array([r[5] for r in rec]), iters=np.array([r[6] for r in rec]), tol=np.array([r[7] for r in rec]), q_out=np.array([r[8][0] for r in rec]),
         err=np.array([[r[8][1], r[8][2], r[8][3]] for r in rec]), dt=np.array([r[10] for r in rec]), caller=np.array([SCL.BANDS.get(r[9], SCL.DEFAULT_BAND)[0] for r in rec]))
print("calls", n, "kin states", len(keys), "max |POE - MuJoCo| over 20 random q per state:", maxdiff, "recorded python solve seconds", float(sum(r[10] for r in rec)))
