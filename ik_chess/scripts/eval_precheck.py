"""Conservative pre-check in front of Kin.solve (#367, measurement; nothing is installed by default). A call is rejected without iterating only when
  P1: the target is beyond the rigorous reach envelope of the arm (solve_classify.Envelope), or
  P2: (callers that check orientation) the closed form finds NO in-band solution over a small grid of the acceptance band.
Gate: ZERO false rejections over the corpus (a rejected call the current solver accepts), and end-to-end digests identical to the baseline run.
usage: eval_precheck.py CASE CORPUS.pkl OUT.json"""
import json
import os
import pickle
import sys
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
import numpy as np  # noqa: E402

case, corpus_f, out = sys.argv[1:4]
sys.argv = [sys.argv[0], case, "/dev/null", "/dev/null"]          # eval_failures.build() reads argv; its run part is not executed here
import importlib.util as _u  # noqa: E402

src = (ROOT / "ik_chess/scripts/eval_failures.py").read_text().split("w, mos, b, uci = build()")[0]
ns = {"__file__": str(ROOT / "ik_chess/scripts/eval_failures.py")}
exec(compile(src, "eval_failures_head", "exec"), ns)
build, T, Player, Kin, SCL, chess = ns["build"], ns["T"], ns["Player"], ns["Kin"], ns["SCL"], ns["chess"]
from ik_chess import arm as A  # noqa: E402

corpus = pickle.load(open(corpus_f, "rb"))
rec = corpus["rec"]
w, mos, b, uci = build()
fd = Kin.solve
envs = {}


def env_of(kin):
    e = envs.get(id(kin))
    if e is None:
        e = envs[id(kin)] = SCL.Envelope(kin)
    return e


def make_precheck(gt, gy, use_p2=True, slack=False):
    def reject(kin, p, yaw, tilt, q0, caller):
        band = SCL.band_of(caller)
        if env_of(kin).beyond(p, band[0]):
            return "P1"
        if use_p2 and caller in ("ik_path", "reachable", "ready_pose"):
            return None if SCL.closed_form_solution(kin, p, yaw, tilt, q0, band, gt, gy, slack) is not None else "P2"
        return None
    return reject


GRIDS = {"P1 only": (None, None, False, False), "P2 3x3 band corners": ((0.0, 1.9, -1.9), (0.0, 0.06, -0.06), True, False), "P2 5x5": ((0.0, 1.0, -1.0, 1.9, -1.9), (0.0, 0.03, -0.03, 0.06, -0.06), True, False),
         "P2 3x3 + 0.55 mm slack": ((0.0, 1.9, -1.9), (0.0, 0.06, -0.06), True, True), "P2 5x5 + 0.55 mm slack": ((0.0, 1.0, -1.0, 1.9, -1.9), (0.0, 0.03, -0.03, 0.06, -0.06), True, True)}
res = dict(case=case, calls=len(rec), grids={})
for name, (gt, gy, p2, sl) in GRIDS.items():
    rj = make_precheck(gt or (0.0,), gy or (0.0,), p2, sl)
    false_rej = caught = fails = 0
    t_check = 0.0
    saved = 0.0
    cache = {}
    reasons = {"P1": 0, "P2": 0}
    for (k, rx, p, y, t, q0, it, tol, outp, caller, dt) in rec:
        kin = w.kins[k]
        if kin.rail is not None and kin.rail_x != rx:
            kin.set_rail(rx)
        ok = SCL.accepted(outp, SCL.band_of(caller))
        key = (k, rx, p.tobytes(), y, t, caller)
        t0 = time.perf_counter()
        if key not in cache:
            cache[key] = rj(kin, p, y, t, q0, caller)
        r = cache[key]
        t_check += time.perf_counter() - t0
        if not ok:
            fails += 1
        if r is not None:
            reasons[r] += 1
            if ok:
                false_rej += 1
            else:
                caught += 1
                saved += dt
    res["grids"][name] = dict(false_rejections=false_rej, failing_calls=fails, rejected_failing=caught, share_of_failing_rejected=round(caught / max(fails, 1), 3), reasons=reasons,
                             solver_seconds_saved=round(saved, 2), precheck_seconds_cached_per_distinct_target=round(t_check, 2), solve_seconds=round(sum(e[10] for e in rec), 2))
    print(name, json.dumps(res["grids"][name]), flush=True)
# ---- end-to-end with the best grid that has zero false rejections ----------------------------------------------------
ok_grids = [n for n, g in res["grids"].items() if g["false_rejections"] == 0 and g["rejected_failing"] > 0]
res["e2e"] = {}
for name in ok_grids:
    gt, gy, p2, sl = GRIDS[name]
    rj = make_precheck(gt or (0.0,), gy or (0.0,), p2, sl)
    stats = dict(n=0, rej=0, t=0.0)

    def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4, rj=rj, stats=stats):
        t0 = time.perf_counter()
        caller = sys._getframe(1).f_code.co_name
        stats["n"] += 1
        if rj(kin, np.asarray(p, float), float(yaw_j), float(tilt_deg), np.asarray(q0, float), caller):
            stats["rej"] += 1
            stats["t"] += time.perf_counter() - t0
            return np.clip(np.asarray(q0, float), A.LO, A.HI), 1.0, 90.0, 3.0
        r = fd(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        stats["t"] += time.perf_counter() - t0
        return r
    if os.environ.get("SKIP_E2E"):
        break
    w2, mos2, b2, uci2 = build()
    ml = mos2 if isinstance(mos2, list) else [mos2]
    pl = Player(w2, mos2, "oracle")
    pl.reset(b2)
    tr = T.attach(w2, ml, 3, pl)
    Kin.solve = solve
    t0 = time.perf_counter()
    r = pl.play(b2, chess.Move.from_uci(uci2))
    wall = time.perf_counter() - t0
    Kin.solve = fd
    dig = tr.digest()
    res["e2e"][name] = dict(ok=bool(r.ok), wall_s=round(wall, 1), baseline_wall_s=round(corpus["wall"], 1), solve_wrapper_seconds=round(stats["t"], 1), calls=stats["n"], rejected=stats["rej"],
                            digest_identical=bool(dig == corpus["digest"]), digest=dig[:16], baseline_digest=corpus["digest"][:16])
    print("e2e", name, json.dumps(res["e2e"][name]), flush=True)
json.dump(res, open(out, "w"), indent=1)
