"""#467: `Motion._press` checked its lower approach column against the PIECES only (the clock was left out because the fingertip touches the button by design), so a heading whose jaw BODY hooks the clock
body was never rejected. With #458's corrected yaw_order the press at e7e5 (long arm 140/150, 40 mm board, seed 5: simtest.digest's game) takes heading 150 and the jaw goes 2-12 mm into the clock body until
the tracking guard aborts. The press stops on button travel (80 % of 6 mm), where the fingertip is still 5.2 mm above the clock top, so the column down to that stop is checked against the clock BODY with no
exemption (the buttons are not collision geoms). The REAL symptom is asserted: both presses complete (no tracking abort), and no collision geom of the pressing arm comes within min_clear of the clock body
at any tick (the harness's own clearance deliberately ignores everything near the clock, which is why it never saw this)."""
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.motion import MIN_CLEAR  # noqa: E402
from simtest.cases import Case  # noqa: E402
from simtest.runner import build  # noqa: E402


def test_the_press_neither_aborts_nor_goes_near_the_clock_body():
    w, mo, pl, b = build(Case(seed=5, arm="extended", square=0.040))
    m, d = w.m, w.d
    gc = int(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "clock_body"))
    arm_g = {k: [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith(f"r{k}_") and (m.geom_contype[g] or m.geom_conaffinity[g])] for k in range(w.nrob)}
    worst = [1.0, None]
    n = [0]

    def hook(srv):
        n[0] += 1
        if n[0] % 2:
            return
        for g in arm_g[srv.k]:
            if np.linalg.norm(d.geom_xpos[g] - d.geom_xpos[gc]) > 0.30 + m.geom_rbound[g] + m.geom_rbound[gc]:
                continue
            dist = float(mujoco.mj_geomDistance(m, d, g, gc, 0.02, None))
            if dist < worst[0]:
                worst[0], worst[1] = dist, (m.geom(g).name, w.clock.t)

    w.clock.hooks.append(hook)
    res = []
    for u in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(u)
        r = pl.play(b, mv)
        b.push(mv)
        res.append((u, r.ok, r.phase, r.why))
    assert all(ok for _u, ok, _p, _w in res), res
    assert worst[0] >= MIN_CLEAR, f"a collision geom of the pressing arm came within {1000 * worst[0]:.2f} mm of the clock body ({worst[1]}); min_clear {1000 * MIN_CLEAR:.1f} mm"
