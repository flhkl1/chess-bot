#!/usr/bin/env python3
"""Item 1 of #542 (#540, PR #539): how chaotic is test_camera_plan's e7e5 place in the start pose?

The test's own flow (real/tests/test_session helpers, MockDriver lag=1.0, piece_jaw=0.15, the long arm with the default camera): plan_move
e7e5 from the exact parking pose (PR #539's fix), then from the parking pose nudged by N(0, eps) rad on the five arm joints. Per run: the
pawn's distance from e5 after the plan (the test's limit is 4.0 mm), plan ok, the placement retries. IK_HOME_FLOOR is read at import:
run once per setting. Run from a checkout of main + PR #539, in ik_chess/:
  IK_HOME_FLOOR=1 python .../chaos540.py OUT.json
"""
import json
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
sys.path.insert(0, os.getcwd())
import chess  # noqa: E402
import numpy as np  # noqa: E402

from real.driver import MockDriver  # noqa: E402
import real.tests.test_session as T  # noqa: E402

out = sys.argv[1]
rng = np.random.default_rng(540)
res = []
for eps in [0.0, 0.0, 1e-9, 1e-9, 1e-9, 1e-9, 1e-6, 1e-6, 1e-6, 1e-6]:
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    s.plan_to_rest(board)
    q0 = np.asarray(s.home, float).copy()
    if eps:
        q0[:5] += rng.normal(0.0, eps, 5)
    t = time.time()
    plan = s.twin.plan_move(board, mv, q0, None)
    w = s.twin.w
    pawn = next((n for n in w.names if w.where.get(n) == ("sq", "e5")), None)
    err = float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy("e5")))) * 1000 if pawn else float("nan")
    tries = (plan.clearance or {}).get("placement_tries")
    res.append(dict(eps=eps, ok=bool(plan.ok), err_mm=round(err, 2), passes=bool(plan.ok and err < 4.0),
                    tries=[t_.get("err_mm") for t_ in tries] if tries else None, seconds=round(time.time() - t, 1)))
    print(json.dumps(res[-1]), flush=True)
    json.dump(dict(home_floor=os.environ.get("IK_HOME_FLOOR", "1"), runs=res), open(out, "w"), indent=1)
