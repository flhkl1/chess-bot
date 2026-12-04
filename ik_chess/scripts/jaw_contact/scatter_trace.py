"""Why does IK_JAW_SOLIMP change the settling of the scattered pieces at world construction (nefc 1878 / ncon 391, stack overflow)? (#364)
Wraps mujoco.mj_step during SimWorld.__init__ and logs, every 10 steps, the contact count and the pair classes (robot-piece, piece-piece, piece-board, robot-board, robot-robot, other) plus the deepest penetration per class.
Run from this folder: python scatter_trace.py ; env knobs as for hop_matrix.py."""
import sys, os, json, collections
from pathlib import Path
import numpy as np, mujoco
ROOT = str(Path(__file__).resolve().parents[3]); sys.path.insert(0, ROOT + "/ik_chess")
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
real = mujoco.mj_step; log = []; k = [0]; box = {}
def cls(m, g):
    b = m.body(int(m.geom_bodyid[g])).name
    return "robot" if (b.startswith("r0_") or b.startswith("r1_")) else ("piece" if b[:2] in ("w_", "b_") else "other:" + b)
def step(m, d, *a, **kw):
    try:
        real(m, d, *a, **kw)
    finally:
        k[0] += 1
        if k[0] % 10 == 0 or k[0] < 3:
            cnt = collections.Counter(); pen = collections.defaultdict(float); jaw = collections.Counter()
            for i in range(d.ncon):
                c = d.contact[i]; a_, b_ = sorted((cls(m, int(c.geom1)), cls(m, int(c.geom2))))
                key = a_ + "|" + (b_ if b_.startswith(("piece", "robot")) else "board/other")
                cnt[key] += 1; pen[key] = max(pen[key], -float(c.dist) * 1000)
                for g in (int(c.geom1), int(c.geom2)):
                    if cls(m, g) == "robot": jaw[m.body(int(m.geom_bodyid[g])).name + ":" + (m.geom(g).name or str(g))] += 1
            log.append(dict(step=k[0], ncon=int(d.ncon), nefc=int(d.nefc), classes=dict(cnt), pen_mm={a: round(v, 2) for a, v in pen.items()}, top_robot_geoms=jaw.most_common(4)))
mujoco.mj_step = step
err = None
try:
    SimWorld(L, seed=5, arm="long", offset_frac=0.0, knight_tidy=True)
except Exception as e:
    err = str(e)[:120]
mujoco.mj_step = real
worst = max(log, key=lambda r: r["ncon"]) if log else None
print("ST", json.dumps(dict(error=err, steps=k[0], worst=worst, first=log[:1], last=log[-1:], solimp=os.environ.get("IK_JAW_SOLIMP"), mem=os.environ.get("IK_MJ_MEMORY"))))
