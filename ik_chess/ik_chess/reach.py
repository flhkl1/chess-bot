"""Reachability gate: every square must be graspable within `max_tilt` degrees of vertical (the user's "all green on the
#31 heat map" requirement), at the pawn-grasp height and the king-grasp height of the layout's piece set, from the
robot's own side. `check_reach` returns the report; `require_reach` raises / warns."""
from __future__ import annotations

import warnings

import numpy as np

from .geometry import PIECE_SETS

SEEDS = (np.array([0.0, 0.2, 0.6, 1.0, 0.0]), np.array([0.0, -0.5, 0.3, 1.4, 0.0]), np.array([0.0, 0.5, 0.7, 0.5, 0.0]),
         np.array([0.0, 0.0, 1.0, 1.0, 0.0]))


def check_reach(world, k=0, max_tilt=15.0, tol_mm=1.0, heights=None):
    """-> dict(ok, worst_tilt, bad=[(square, needed_tilt)], per_square={sq: min |tilt| that works (deg) or None}).
    `heights` (TCP heights in m over each square's surface): replaces the default pawn / king grasp heights, e.g. the grasp heights and the transport height of a taller piece set (#559)."""
    L, kin = world.L, world.kins[k]
    ps = PIECE_SETS[L.piece_set]
    s = L.piece_scale
    hh = list(heights) if heights is not None else [L.piece_height("pawn"), 0.65 * L.piece_height("king")]        # pawn grasp height ~ its own height; king grasp 65 % up: the real pieces (#146); above the surface under each square
    tilts = [0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0] + ([] if max_tilt <= 15 else [20.0, -20.0, 30.0, 40.0])
    per, bad = {}, []
    for f in "abcdefgh":
        for r in "12345678":
            sq = f + r
            xy = L.square_xy(sq)
            need = 0.0
            for z in [L.top_at(xy) + h for h in hh]:
                got = None
                for t in tilts:
                    for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
                        for sd in SEEDS:
                            q, e, te, he = kin.solve([xy[0], xy[1], z], yaw, t, sd, iters=60)
                            if e < tol_mm * 1e-3 and te < 2.0 and abs(he) < 0.05:
                                got = abs(t)
                                break
                        if got is not None:
                            break
                    if got is not None:
                        break
                need = max(need, 99.0 if got is None else got)
            per[sq] = None if need >= 99 else need
            if need > max_tilt:
                bad.append((sq, need))
    worst = max((v for v in per.values() if v is not None), default=0.0)
    return dict(ok=not bad, worst_tilt=worst, bad=bad, per_square=per, max_tilt=max_tilt)


def require_reach(world, k=0, max_tilt=15.0, strict=False):
    rep = check_reach(world, k, max_tilt)
    if not rep["ok"]:
        msg = f"layout fails the <= {max_tilt:.0f} deg tilt gate on {len(rep['bad'])} squares: {rep['bad'][:8]}"
        if strict:
            raise RuntimeError(msg)
        warnings.warn(msg)
    return rep
