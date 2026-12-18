"""Carry height from the pieces on the carried piece's path (issue #109). Pure geometry, no simulator.

The carried piece's footprint sweeps a corridor along the transport path. A piece (other than the carried one) is ON the corridor when its
centre is within r_held + r_piece + XY_CLEAR of the path in plan view. The carried piece's base must pass above the top of every such piece by
CARRY_MARGIN, and above nothing else: a clear corridor means a low carry, a king in the corridor means a high one.

CARRY_MARGIN (10 mm) is a documented parameter: the servo tracks the planned TCP within a few mm in free space (clean-game p99 22 mm of TCP
deviation is a path-shape error, but the HEIGHT error at 20 ms ticks is 1-3 mm), the piece hangs 2-4 mm lower than planned in the jaws before it is seated
(release diagnosis: queen 3.7 mm, king 2-3.4 mm), and the executed spline dips 0.5-2 mm. 10 mm covers the sum with margin; the collision check
(PREF_CLEAR 5 mm, exact stream) is the second line of defence, never this number alone."""
from __future__ import annotations

import os

import numpy as np

CARRY_MARGIN = float(os.environ.get("IK_CARRY_MARGIN", "0.010"))      # m: held base above the tallest piece on the corridor
XY_CLEAR = float(os.environ.get("IK_CARRY_XY_CLEAR", "0.006"))        # m: plan-view clearance that still counts as "on the corridor"
MIN_COLUMN = 0.045                                                    # m: shortest descent/retreat column above the landing point (the column search needs > 35 mm)


def dist_to_polyline(pt, poly):
    """Plan-view distance from point pt (2,) to the polyline poly (N,2)."""
    poly = np.asarray(poly, float)
    if len(poly) == 1:
        return float(np.linalg.norm(poly[0] - pt))
    a, b = poly[:-1], poly[1:]
    ab = b - a
    t = np.clip(((pt - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(a + t[:, None] * ab - pt, axis=1).min())


def on_corridor(poly_xy, r_held, obstacles, xy_clear=XY_CLEAR):
    """Obstacles (name, xy, r, h) whose centre lies within r_held + r + xy_clear of the plan-view path.

    A neighbour the path only MOVES AWAY from does not count: the carried piece starts beside it (they stand on adjacent squares, their footprints do not overlap) and no later point of the path is closer.
    Without this, on the 27 mm stock board every pawn next to its king (e7 beside e8: 27.25 mm apart against r_held + r_king + 6 mm = 31 mm) saw the king on its corridor and was carried 95 mm high
    for a two-square push. A single-point `poly_xy` (the landing square: its neighbours stand around it) is never filtered."""
    poly = np.asarray(poly_xy, float)
    out = []
    for o in obstacles:
        c = np.asarray(o[1], float)
        d = dist_to_polyline(c, poly)
        if d > r_held + o[2] + xy_clear:
            continue
        if len(poly) >= 2:
            d0 = float(np.linalg.norm(poly[0] - c))
            if d0 - d <= 1e-4 and d0 >= r_held + o[2]:
                continue
        out.append(o)
    return out


def corridor_height(poly_xy, r_held, obstacles, xy_clear=XY_CLEAR):
    """(height of the tallest piece on the corridor (0.0 if empty), its name or None)."""
    hit = on_corridor(poly_xy, r_held, obstacles, xy_clear)
    if not hit:
        return 0.0, None
    o = max(hit, key=lambda o: o[3])
    return float(o[3]), o[0]


def arc_clears(arc, base_off_z, board_top, r_held, obstacles, margin=CARRY_MARGIN, xy_clear=XY_CLEAR, off_xy=(0.0, 0.0), top_at=None):
    """True if along the TCP path `arc` (N,3) the carried piece's base (TCP z + base_off_z, base_off_z < 0) stays at least `margin` above the top of
    every obstacle it overlaps in plan view (an obstacle stands on the surface under it: `top_at(xy)` when given, else the flat `board_top`). Returns (ok, worst slack in m: base height - (obstacle top + margin), min over overlapped points; +inf if none)."""
    arc = np.asarray(arc, float)
    base = arc[:, 2] + base_off_z
    worst = np.inf
    centre = arc[:, :2] + np.asarray(off_xy, float)                     # the carried piece's centre, not the TCP: the pad stands one piece radius + margin off the piece
    for _n, xy, r, h in obstacles:
        d = np.linalg.norm(centre - np.asarray(xy, float), axis=1)
        sel = d <= r_held + r + xy_clear
        if sel.any():
            ground = board_top if top_at is None else float(top_at(np.asarray(xy, float)))
            worst = min(worst, float((base[sel] - (ground + h + margin)).min()))
    return worst >= 0.0, worst
