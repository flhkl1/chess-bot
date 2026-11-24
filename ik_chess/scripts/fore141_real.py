"""#141: does the REAL Nov 21 elbow stall (13:08, runs/20261121_130855) show the forearm-versus-shoulder contact? Replay the logged commanded (planned) and measured joints through the twin's geometry (stock rig,
calib/ik_real.json) and measure the forearm-to-shoulder-housing distance (mm, negative = penetration) along each run; clean runs for contrast.
    python fore141_real.py RUNS_DIR OUT.json [run ids]"""
import json, os, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "osmesa")
import mujoco
from nov21_validate import build

runs_dir = Path(sys.argv[1]); out = sys.argv[2]
ids = sys.argv[3:] or ["20261121_130855", "20261121_134027", "20261121_150703", "20261121_181755", "20261121_184503"]
cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json"))
tw = s.twin
cl = tw.mo.cl
m, pd = cl.pm, cl.pd
print("forearm geoms", cl.fore_g, "non-adjacent proximal", sorted({m.body(int(m.geom_bodyid[g])).name for g in cl.far_prox_g}))


def dist(q5):
    pd.qpos[:] = tw.w.d.qpos
    for a, v in zip(cl.rb["qadr"][:5], q5):
        pd.qpos[a] = v
    mujoco.mj_kinematics(m, pd)
    return min(mujoco.mj_geomDistance(m, pd, g1, g2, 0.05, None) for g1 in cl.far_prox_g for g2 in cl.fore_g) * 1000.0


res = {}
for r in ids:
    rows = [json.loads(l) for l in open(runs_dir / r / "joints.jsonl")]
    if not rows or "meas" not in rows[0]:
        continue
    c = np.array([x["cmd"][:5] for x in rows], float); me = np.array([x["meas"][:5] for x in rows], float)
    dc = np.array([dist(q) for q in c]); dm = np.array([dist(q) for q in me])
    lag = np.degrees(np.abs(c - me)).max(1)
    k = int(np.argmin(dc))
    res[r] = dict(rows=len(rows), cmd_min_mm=float(dc.min()), cmd_min_row=k, meas_min_mm=float(dm.min()), cmd_rows_under_1mm=int((dc < 1.0).sum()), cmd_rows_penetrating=int((dc < 0).sum()),
                  last_row=dict(cmd_mm=float(dc[-1]), meas_mm=float(dm[-1]), lag_deg=float(lag[-1]), elbow_lag_deg=float(np.degrees(c[-1, 2] - me[-1, 2]))))
    print(r, json.dumps(res[r]), flush=True)
json.dump(res, open(out, "w"), indent=1)
