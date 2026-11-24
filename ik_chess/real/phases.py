"""Phase tag of every tick of a plan (written into joints.jsonl by the recorder): transit, approach, descent, close, lift, carry, place, release, retreat.
The per-phase deviation data of the next real sessions calibrates the near-piece guard (#147): floor = p99 of clean deviation per phase plus a margin."""
from __future__ import annotations

import numpy as np

PHASES = ("transit", "approach", "descent", "close", "lift", "carry", "place", "release", "retreat")


def plan_phases(plan, tcp_z, descent_m=0.025, lift_ticks=40, place_m=0.025):
    """-> list of phase names, one per tick. Rules (from the planner's segment kind per tick `plan.kinds`, the jaw command and the TCP height):
    move/park -> transit; approach -> approach, or descent within `descent_m` of the lowest point of that stretch; the jaw closing (after a grasp checkpoint) -> close; the `lift_ticks` after it -> lift; carry -> carry, or place
    within `place_m` of its lowest point; the jaw opening after a carry -> release; retreat -> retreat. Without kinds every tick is `transit`."""
    traj = np.asarray(plan.traj, float)
    n = len(traj)
    kinds = getattr(plan, "kinds", None)
    if kinds is None or len(kinds) != n:
        return ["transit"] * n
    z = np.array([tcp_z(q[:5]) for q in traj])
    g = traj[:, 5]
    out = ["transit"] * n
    for i, k in enumerate(kinds):
        out[i] = {"move": "transit", "park": "transit", "approach": "approach", "carry": "carry", "retreat": "retreat", "press": "approach"}.get(k, "transit")
    # descent: the lowest stretch of each approach run; place: the lowest stretch of each carry run
    for kind, low, name, tol in (("approach", "approach", "descent", descent_m), ("carry", "carry", "place", place_m)):
        i = 0
        while i < n:
            if kinds[i] == kind:
                j = i
                while j < n and kinds[j] == kind:
                    j += 1
                zmin = z[i:j].min()
                for t in range(i, j):
                    if z[t] <= zmin + tol and t > i:
                        out[t] = name
                i = j
            else:
                i += 1
    # close / lift after each grasp checkpoint; release = the jaw opening after a carry
    cks = sorted(c[0] for c in getattr(plan, "checkpoints", []))
    for c in cks:
        t0 = c
        while t0 > 0 and g[t0 - 1] > g[t0] + 1e-6:
            t0 -= 1
        for t in range(t0, c + 1):
            out[t] = "close"
        for t in range(c + 1, min(n, c + 1 + lift_ticks)):
            out[t] = "lift"
    for t in range(1, n):
        if g[t] > g[t - 1] + 1e-4 and kinds[t] in ("carry", "retreat") and out[t] != "close":
            out[t] = "release"
    return out
