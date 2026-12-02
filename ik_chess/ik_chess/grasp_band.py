"""[CORE] Grip band of a piece, derived from its simulated mesh (#192): the TCP heights at which the jaw pad touches the straight body, never a slope.

The simulator's pieces are lathe meshes of `pieces.profile_points` (radii at slice mid-heights, linear between samples). The pad contact patch is `PAD_EXTENT_MM` tall and its centre sits `PAD_DZ_MM`
BELOW the TCP (measured in the sim: jaw contact z minus TCP z = -5.97 +- 0.65 mm on the kripner pawn, -5.67 +- 0.81 mm on the polyhaven pawn, 108 grasps). The older chooser (`grasp_height.choose_height`)
put the pad AT the TCP: its "flat band" was 6 mm above where the pad really is. A pad height is in the band when every mesh segment the patch overlaps is within `MAX_TILT_DEG` of vertical (surface
normal within that many degrees of horizontal) and the piece width there fits the jaw opening."""
from __future__ import annotations

import numpy as np

PAD_DZ_MM = 6.0                     # TCP height minus pad-contact height, measured (see above)
PAD_EXTENT_MM = 4.0                 # vertical extent of the pad contact patch (assumed, as grasp_height.py)
MAX_TILT_DEG = 10.0                 # surface normal within this angle of horizontal
MIN_WIDTH_MM, MAX_WIDTH_MM = 6.0, 50.0       # piece diameter the stock jaws close on / open to
Z_LO_MM = 3.0                       # no contact on the base flange
STEP_MM = 0.25


def segment_tilts(pts):
    """[(z0, z1, deg from vertical)] of the mesh profile segments (+ = the radius grows with height)."""
    z = np.array([p[0] for p in pts], float)
    r = np.array([p[1] for p in pts], float)
    return [(float(z[i]), float(z[i + 1]), float(np.degrees(np.arctan((r[i + 1] - r[i]) / max(z[i + 1] - z[i], 1e-9))))) for i in range(len(z) - 1)]


def pad_ok(pts, z_mm, extent_mm=PAD_EXTENT_MM, max_tilt=MAX_TILT_DEG):
    """Is a pad patch centred at z_mm (above the base) on the straight body? -> (ok, steepest overlapped segment deg, min diameter mm)."""
    lo, hi = (z_mm - extent_mm / 2) / 1000.0, (z_mm + extent_mm / 2) / 1000.0
    top = pts[-1][0]
    if hi > top + 1e-9 or lo < Z_LO_MM / 1000.0 - 1e-9:
        return False, float("nan"), float("nan")
    seg = max([abs(s) for a, b, s in segment_tilts(pts) if b > lo + 1e-5 and a < hi - 1e-5] + [0.0])
    zs = np.linspace(lo, hi, 9)
    d = 2000.0 * np.interp(zs, [p[0] for p in pts], [p[1] for p in pts])
    return bool(seg <= max_tilt and d.min() >= MIN_WIDTH_MM and d.max() <= MAX_WIDTH_MM), seg, float(d.min())


def grip_bands(pset, typ, **kw):
    """All straight-body runs as TCP height ranges: [dict(lo_mm, hi_mm, centre_mm, width_mm)] (TCP above the base), widest first."""
    from .pieces import profile_points
    pts = profile_points(typ, 1.0, pset)
    h = pts[-1][0] * 1000.0
    pads = np.arange(Z_LO_MM, h, STEP_MM)
    ok = np.array([pad_ok(pts, z, **kw)[0] for z in pads])
    idx = np.flatnonzero(ok)
    runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1) if len(idx) else []
    out = [dict(lo_mm=float(pads[r[0]] + PAD_DZ_MM), hi_mm=float(pads[r[-1]] + PAD_DZ_MM), centre_mm=float(0.5 * (pads[r[0]] + pads[r[-1]]) + PAD_DZ_MM), width_mm=float(pads[r[-1]] - pads[r[0]]))
           for r in runs]
    return sorted(out, key=lambda b: -b["width_mm"])


def band_of(pset, typ, tcp_mm, **kw):
    """The band (from grip_bands) that contains the TCP height tcp_mm, else None."""
    for b in grip_bands(pset, typ, **kw):
        if b["lo_mm"] - 1e-9 <= tcp_mm <= b["hi_mm"] + 1e-9:
            return b
    return None
