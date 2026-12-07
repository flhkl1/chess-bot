"""Why do NOT_CONVERGED solves fail? (#367 measurement) For the failing calls of a corpus whose target has a verified in-band closed-form solution: re-run the numeric solver from the SAME seed with 4x the iterations, and from the closed-form
solution as the seed. usage: eval_nonconv.py CASE CORPUS.pkl [MAX_TARGETS]"""
import json, os, pickle, sys
from pathlib import Path
os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
import numpy as np
case, corpus_f = sys.argv[1:3]
maxn = int(sys.argv[3]) if len(sys.argv) > 3 else 400
sys.argv = [sys.argv[0], case, "/dev/null", "/dev/null"]
src = (ROOT / "ik_chess/scripts/eval_failures.py").read_text().split("w, mos, b, uci = build()")[0]
ns = {"__file__": str(ROOT / "ik_chess/scripts/eval_failures.py")}
exec(compile(src, "head", "exec"), ns)
SCL, build = ns["SCL"], ns["build"]
from ik_chess.arm import Kin
rec = pickle.load(open(corpus_f, "rb"))["rec"]
w, mos, b, uci = build()
seen, n, c = set(), 0, dict(targets=0, iters240=0, seeded_by_closed_form=0, both=0, neither=0, seed_dist_median=[])
for (k, rx, p, y, t, q0, it, tol, outp, caller, dt) in rec:
    band = SCL.band_of(caller)
    if SCL.accepted(outp, band):
        continue
    key = (k, rx, p.tobytes(), y, t, caller)
    if key in seen:
        continue
    seen.add(key)
    kin = w.kins[k]
    if kin.rail is not None and kin.rail_x != rx:
        kin.set_rail(rx)
    qs = SCL.closed_form_solution(kin, p, y, t, q0, band)
    if qs is None:
        continue
    n += 1
    if n > maxn:
        break
    c["targets"] += 1
    a = SCL.accepted(Kin.solve(kin, p, y, t, q0, iters=it * 4), band)
    b_ = SCL.accepted(Kin.solve(kin, p, y, t, qs, iters=it), band)
    c["iters240"] += int(a)
    c["seeded_by_closed_form"] += int(b_)
    c["both"] += int(a and b_)
    c["neither"] += int((not a) and (not b_))
    c["seed_dist_median"].append(float(np.abs(qs - q0).max()))
c["seed_dist_median"] = float(np.median(c["seed_dist_median"])) if c["seed_dist_median"] else None
print(json.dumps(dict(case=case, **c)))
