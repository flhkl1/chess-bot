"""Grasp height per piece type chosen from the MEASURED radius profile (#142): the whole pad contact must sit where the piece's surface is nearly vertical.

Why: with pad friction mu the friction angle is atan(mu) (16.7 deg at 0.3). A pad on a surface sloping more than that squeezes the piece out however hard the jaws close (the real queen slipped and fell when the pads
closed on the crown flare, 2026-11-21; the rook flare in the sim). One fraction of the height cannot suit every piece: the knight's 24 mm is a -33.6 deg step.

Profile: `piece_profiles.json` radius samples at 5 mm bin centres (the planner's `pieces.profile_points`). The surface slope at height z is the 5 mm secant of r(z) (the silhouette is only known at that resolution).
The pad contact is `pad_extent_mm` tall (ASSUMED 5 mm = one slice: the stock jaw pad's vertical contact patch has not been measured; set `setup.pad_extent_mm`): the contact [z - e/2, z + e/2] must overlap no centre-to-centre profile segment steeper than max_slope_deg.
The chosen centre is the feasible one nearest the planner's preferred height. If no height passes, the least-bad one is returned and flagged."""
from __future__ import annotations

import numpy as np

SECANT_MM = 5.0


def slope_deg(z_m, r_m, z):
    """5 mm secant slope (deg, + = the radius grows with height) of the piecewise-linear profile at height z (m)."""
    h = 0.5 * SECANT_MM / 1000.0
    lo, hi = max(z - h, z_m[0]), min(z + h, z_m[-1])
    if hi - lo < 1e-9:
        return 0.0
    return float(np.degrees(np.arctan((np.interp(hi, z_m, r_m) - np.interp(lo, z_m, r_m)) / (hi - lo))))


def contact_max_slope(z_m, r_m, z, extent_m):
    zs = np.linspace(z - extent_m / 2, z + extent_m / 2, 9)
    return max(abs(slope_deg(z_m, r_m, float(u))) for u in zs)


def segment_slopes(pts):
    """Centre-to-centre segment slopes (deg) of the profile: [(z0, z1, slope)] (the 5 mm slices the cameras resolve)."""
    z = np.array([p[0] for p in pts], float)
    r = np.array([p[1] for p in pts], float)
    return [(float(z[i]), float(z[i + 1]), float(np.degrees(np.arctan((r[i + 1] - r[i]) / max(z[i + 1] - z[i], 1e-9))))) for i in range(len(z) - 1)]


def overlap_slope(segs, lo, hi, eps=1e-4):
    """Steepest |slope| of any segment the contact [lo, hi] overlaps by more than eps (touching an end point is not overlap)."""
    return max([abs(sl) for z0, z1, sl in segs if z1 > lo + eps and z0 < hi - eps] + [0.0])


MAX_Z_FRAC = {"knight": 0.6}          # the knight is grasped on its round body, never on the head (not round)


def choose_height(pts, preferred_m, pad_extent_mm=5.0, max_slope_deg=8.0, z_lo_mm=4.0, max_z_frac=1.0):
    """pts: [(z, r)] metres. The pad contact [c - e/2, c + e/2] must overlap no profile segment steeper than `max_slope_deg`. Returns (height_m, steepest overlapped segment deg, ok): the feasible centre nearest the
    preferred height; if none is feasible, the least steep one nearest it (ok False)."""
    segs = segment_slopes(pts)
    e = pad_extent_mm / 1000.0
    top = pts[-1][0] * max_z_frac
    cands = np.arange(z_lo_mm / 1000.0 + e / 2, top - e / 2 + 1e-9, 0.00025)
    if not len(cands):
        return float(preferred_m), float("nan"), False
    sl = np.array([overlap_slope(segs, c - e / 2, c + e / 2) for c in cands])
    ok = sl < max_slope_deg
    if ok.any():
        i = np.flatnonzero(ok)[int(np.argmin(np.abs(cands[ok] - preferred_m)))]
        return float(cands[i]), float(sl[i]), True
    best = sl.min()
    near = np.flatnonzero(sl <= best + 1.5)
    i = near[int(np.argmin(np.abs(cands[near] - preferred_m)))]
    return float(cands[i]), float(sl[i]), False


def choose_all(pset, preferred, pad_extent_mm=5.0, max_slope_deg=8.0, mu=0.3):
    """-> {type: dict(height_m, slope_deg, ok, friction_margin_deg, preferred_m, preferred_slope_deg)}. `preferred`: {type: TCP height (m) the planner would use}. friction_margin = atan(mu) - slope."""
    from ik_chess.pieces import profile_points
    out = {}
    fa = float(np.degrees(np.arctan(mu)))
    for t, pref in preferred.items():
        pts = profile_points(t, 1.0, pset)
        z_m = np.array([p[0] for p in pts]); r_m = np.array([p[1] for p in pts])
        h, sl, ok = choose_height(pts, pref, pad_extent_mm, max_slope_deg, max_z_frac=MAX_Z_FRAC.get(t, 1.0))
        out[t] = dict(height_m=h, slope_deg=sl, ok=ok, friction_margin_deg=fa - sl, preferred_m=pref,
                      preferred_slope_deg=overlap_slope(segment_slopes(pts), pref - pad_extent_mm / 2000.0, pref + pad_extent_mm / 2000.0), secant_slope_deg=contact_max_slope(z_m, r_m, h, pad_extent_mm / 1000.0))
    return out
