"""#322/#338/#373: the put-down re-plan, shared by the real-rig Twin (a dry run that is executed, `Twin._plan_move`) and the simulator Player (`Player.play_placed`).

A move whose piece ends more than PLACE_TOL_MM from its square centre after the release is played again with the put-down heading that landed too far excluded (deterministic: the next-best heading by
the planner's own ranking), up to PLACE_TRIES times, keeping the attempt with the smallest error and stopping at the first one within the tolerance. The planner's margins are untouched: every retry is a
full plan under the same rules. The caller supplies how to run one attempt and how to read it; the world ends in the state of the attempt that is returned."""
from __future__ import annotations

import numpy as np

PLACE_TOL_MM = 3.0               # a move whose piece ends more than this far from the square centre is re-planned with another put-down heading
PLACE_TRIES = 4                  # at most this many other headings, each a full re-plan; the best (smallest error) attempt is kept


def replan_for_placement(first, run, err_of, ok_of, yaw_of, set_avoid, checkpoint, restore, tol=PLACE_TOL_MM, tries=PLACE_TRIES):
    """`first`: the result of the first attempt. run(): plays another attempt from the same start and returns its result. err_of(r): the piece's distance from its square (mm, nan when unknown).
    ok_of(r): the attempt succeeded. yaw_of(): put-down heading (deg) of the attempt run last (None when none). set_avoid(tuple of rad): headings the planner must skip. checkpoint() / restore(c): the world.
    Returns (best result, tried) with tried = None when no retry was needed."""
    err = err_of(first)
    if not ok_of(first) or not np.isfinite(err) or err <= tol:
        return first, None
    best, best_err, ck_best = first, err, checkpoint()
    tried, avoid = [dict(yaw_deg=yaw_of(), err_mm=round(float(err), 2))], []
    try:
        for _ in range(tries):
            y = yaw_of()
            if y is None:
                break
            avoid.append(float(np.deg2rad(y)))
            set_avoid(tuple(avoid))
            p = run()
            e = err_of(p)
            tried.append(dict(yaw_deg=yaw_of(), err_mm=None if not np.isfinite(e) else round(float(e), 2), ok=bool(ok_of(p))))
            if ok_of(p) and np.isfinite(e) and e < best_err:
                best, best_err, ck_best = p, e, checkpoint()
            if best_err <= tol:
                break
    finally:
        set_avoid(())
    restore(ck_best)
    return best, tried
