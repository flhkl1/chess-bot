"""Classify the failing Kin.solve calls of one planned move (#367, measurement). Records every solve call of a baseline run (inputs, outputs, caller, time), pickles the corpus, classifies the failures
(ik_chess/solve_classify.py), and checks whether a failed output ever seeds a later solve.
usage: eval_failures.py CASE OUT.json CORPUS.pkl     CASE: stock_e2e4 | long_e2e4 | rail_f6h5 | capture"""
import collections
import json
import os
import pickle
import sys
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

import matrix_check as MC  # noqa: E402
import scorecard as SC  # noqa: E402
from ik_chess import solve_classify as SCL  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from simtest import trace as T  # noqa: E402

case, out, corpus_f = sys.argv[1:4]
if os.environ.get("IK_SOLVER"):
    raise SystemExit("unset IK_SOLVER")


def build():
    if case in ("stock_e2e4", "capture", "long_e2e4"):
        arm, board = ("long", "b57") if case == "long_e2e4" else ("stock", "team27")
        L = SC.make_layout(arm, board, MC.resolve_set("measured"), SC.NEAR_GAP[(arm, board)], SC.RISER_MM.get((arm, board), 5.5) * 1e-3, "team")
        w = SimWorld(L, seed=1, arm=MC.ARMS[arm], offset_frac=0.0, knight_tidy=True)
        fen, uci = (chess.STARTING_FEN, "e2e4") if case != "capture" else ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "e4d5")
        b = chess.Board(fen)
        w.setup(b)
        w.reset_arms()
        mos = [Skills(w, k, log=None) for k in range(2)]
        for m in mos:
            m.tilts = tuple(t for t in m.tilts if abs(t) <= 15.0)
    else:
        import games
        import rail_bwood
        from real.wrist_housing import housing_geoms
        setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
        WG = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
        J = json.loads((ROOT / "hardware/simul_rail/layout_Bwood_lean.json").read_text())
        fen, uci, _ = games.position("immortal", 13)
        L, bd = rail_bwood.build(J, 2, None)
        b = chess.Board(fen)
        L = L.with_(robot_white=(bool(b.turn),), yaw_deg=(180.0 if bd["row"] == 1 else 0.0) + (180.0 if b.turn else 0.0), wrist_geoms=WG)
        Skills.RAIL_V, Skills.RAIL_A = 0.07, 0.4
        w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
        w.setup(b)
        w.reset_arms()
        mos = Skills(w, 0, log=None)
        mos.at_home = True
    return w, mos, b, uci


w, mos, b, uci = build()
ml = mos if isinstance(mos, list) else [mos]
if os.path.exists(corpus_f) and not os.environ.get("FORCE_RERUN"):          # reclassify a saved corpus without playing the move again
    C = pickle.load(open(corpus_f, "rb"))
    rec, wall, dig = C["rec"], C["wall"], C["digest"]
else:
    rec = []
    inner = Kin.solve

    def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        t0 = time.perf_counter()
        r = inner(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        dt = time.perf_counter() - t0
        rec.append((w.kins.index(kin), float(kin.rail_x), np.array(p, float), float(yaw_j), float(tilt_deg), np.array(q0, float), iters, tol, (np.array(r[0]), r[1], r[2], r[3]), sys._getframe(1).f_code.co_name, dt))
        return r

    Kin.solve = solve
    pl = Player(w, mos, "oracle")
    pl.reset(b)
    tr = T.attach(w, ml, 3, pl)
    t0 = time.perf_counter()
    res = pl.play(b, chess.Move.from_uci(uci))
    wall = time.perf_counter() - t0
    Kin.solve = inner
    dig = tr.digest()
    print(json.dumps(dict(case=case, ok=bool(res.ok), wall_s=round(wall, 1), calls=len(rec), digest=dig[:16])), flush=True)
    pickle.dump(dict(case=case, rec=rec, digest=dig, wall=wall), open(corpus_f, "wb"), protocol=4)

# ---- classify the failures -------------------------------------------------------------------------------
envs = {}
by_class = collections.defaultdict(lambda: [0, 0.0])           # class -> [calls, seconds]
by_caller = collections.defaultdict(lambda: [0, 0, 0.0])       # caller -> [calls, failing calls, seconds in failing calls]
cache = {}
seen_seed = collections.defaultdict(int)
for e in rec:
    seen_seed[np.round(e[5], 12).tobytes()] += 1
fail_idx = []
for i, (k, rx, p, y, t, q0, it, tol, outp, caller, dt) in enumerate(rec):
    band = SCL.band_of(caller)
    ok = SCL.accepted(outp, band)
    by_caller[caller][0] += 1
    if ok:
        continue
    by_caller[caller][1] += 1
    by_caller[caller][2] += dt
    fail_idx.append(i)
    kin = w.kins[k]
    if kin.rail is not None and kin.rail_x != rx:
        kin.set_rail(rx)
    if (k, rx) not in envs:
        envs[(k, rx)] = SCL.Envelope(kin)
    key = (k, rx, p.tobytes(), y, t, caller)
    if key not in cache:
        cache[key] = SCL.classify(kin, envs[(k, rx)], p, y, t, q0, caller)
    c = cache[key]
    by_class[c][0] += 1
    by_class[c][1] += dt
# (c) does a failed output seed a later call?
seeded = 0
later_q0 = {}
for j in range(len(rec) - 1, -1, -1):
    pass
q0_first = {}
for j, e in enumerate(rec):
    q0_first.setdefault(np.round(e[5], 12).tobytes(), []).append(j)
for i in fail_idx:
    kb = np.round(rec[i][8][0], 12).tobytes()
    if any(j > i for j in q0_first.get(kb, [])):
        seeded += 1
tot_fail_s = sum(v[1] for v in by_class.values())
summary = dict(case=case, calls=len(rec), failing=len(fail_idx), failing_seconds=round(tot_fail_s, 2), solve_seconds=round(sum(e[10] for e in rec), 2), wall_s=round(wall, 1),
               classes={c: dict(calls=v[0], seconds=round(v[1], 2), share_of_failing_calls=round(v[0] / max(len(fail_idx), 1), 3)) for c, v in sorted(by_class.items())},
               by_caller={c: dict(calls=v[0], failing=v[1], failing_seconds=round(v[2], 2)) for c, v in by_caller.items()},
               distinct_failing_targets=len(cache), failed_outputs_that_seed_a_later_call=seeded, envelope=dict(bound_m=round(next(iter(envs.values())).bound, 4) if envs else None))
print(json.dumps(summary), flush=True)
json.dump(summary, open(out, "w"), indent=1)
