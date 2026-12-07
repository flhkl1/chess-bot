"""Why does the closed-form pre-check falsely reject calls the numeric solver accepts? (#367 measurement) usage: eval_falserej.py CASE CORPUS.pkl"""
import json, os, pickle, sys
from pathlib import Path
os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
import numpy as np
case, corpus_f = sys.argv[1:3]
sys.argv = [sys.argv[0], case, "/dev/null", "/dev/null"]
src = (ROOT / "ik_chess/scripts/eval_failures.py").read_text().split("w, mos, b, uci = build()")[0]
ns = {"__file__": str(ROOT / "ik_chess/scripts/eval_failures.py")}
exec(compile(src, "head", "exec"), ns)
SCL, build = ns["SCL"], ns["build"]
from ik_chess import arm as A
rec = pickle.load(open(corpus_f, "rb"))["rec"]
w, mos, b, uci = build()
C = SCL.C
print("closed-form chain lo/hi vs arm LO/HI:\n", np.round(C._chain(w.kins[0]).lo, 4), np.round(C._chain(w.kins[0]).hi, 4), "\n", np.round(A.LO, 4), np.round(A.HI, 4))
rows = []
seen = set()
for (k, rx, p, y, t, q0, it, tol, outp, caller, dt) in rec:
    band = SCL.band_of(caller)
    if not SCL.accepted(outp, band):
        continue
    kin = w.kins[k]
    if kin.rail is not None and kin.rail_x != rx:
        kin.set_rail(rx)
    key = (k, rx, p.tobytes(), y, t, caller)
    if key in seen:
        continue
    seen.add(key)
    # (1) the pre-check as run in eval_precheck (model limits, grid 5x5)
    hit = SCL.closed_form_solution(kin, p, y, t, q0, band)
    if hit is not None:
        continue
    q = outp[0]
    t_q, y_q = kin.tilt_yaw_deg(q); p_q = kin.fk(q)[0]
    # (2) closed form at the EXACT pose of the numeric solution (it must find q itself, or the closed form is incomplete)
    r_exact = C.solve_closed_form(kin, p_q, y_q, t_q, q0)
    r_arm = C.solve_closed_form(kin, p_q, y_q, t_q, q0, lo=A.LO, hi=A.HI)
    chain = C._chain(kin)
    rows.append(dict(caller=caller, e_mm=round(outp[1] * 1000, 4), te=round(outp[2], 3), he=round(outp[3], 4), q=np.round(q, 3).tolist(), q_margin_lo=np.round(q - A.LO, 3).tolist(), q_margin_hi=np.round(A.HI - q, 3).tolist(),
                     outside_model_range=bool(((q < chain.lo) | (q > chain.hi)).any()), cf_at_numeric_pose_model_limits=None if r_exact is None else round(float(r_exact[1]), 7), cf_at_numeric_pose_arm_limits=None if r_arm is None else round(float(r_arm[1]), 7)))
print("distinct accepted targets the pre-check would reject:", len(rows), "of", len(seen))
print("  of which outside the closed form's model joint range:", sum(r["outside_model_range"] for r in rows))
print("  closed form finds the numeric solution's own pose with model limits:", sum(r["cf_at_numeric_pose_model_limits"] is not None for r in rows), " with arm limits:", sum(r["cf_at_numeric_pose_arm_limits"] is not None for r in rows))
for r in rows[:12]:
    print(json.dumps(r))
