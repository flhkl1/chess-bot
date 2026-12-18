"""[CORE] Grasp height per piece type chosen from the radius profile (#142, #167: ONE chooser, used by the sim player (ik_chess.motion) and the real runner (real.twin)): the whole pad contact must sit where the piece's surface is nearly vertical.

Why: with pad friction mu the friction angle is atan(mu) (16.7 deg at 0.3). A pad on a surface sloping more than that squeezes the piece out however hard the jaws close (the real queen slipped and fell when the pads
closed on the crown flare, 2026-11-21; the rook flare in the sim). One fraction of the height cannot suit every piece: the knight's 24 mm is a -33.6 deg step.

Profile: `piece_profiles.json` radius samples at 5 mm bin centres (the planner's `pieces.profile_points`). The surface slope at height z is the 5 mm secant of r(z) (the silhouette is only known at that resolution).
The pad contact is `pad_extent_mm` tall (ASSUMED 4 mm, inside one 5 mm slice: the stock jaw pad's vertical contact patch has not been measured; set `setup.pad_extent_mm`): the contact [z - e/2, z + e/2] must overlap no sample-to-sample profile segment steeper than max_slope_deg, and the height is the centre of the flat band.
The chosen centre is the feasible one nearest the planner's preferred height. If no height passes, the least-bad one is returned and flagged.

Centre of mass (`min_above_com_mm`, off by default; the long rig sets it): two pads on a turned piece touch it on rings, so the grip is a HINGE about the jaw
line, held only by the pads' small spin friction. Gripped above its centre of mass the piece hangs from that hinge and gravity keeps it upright; at or below
it the hinge is neutral or unstable and the piece swings in the jaws (2026-12-07: the long arm's 81 mm wooden queen, gripped at 27.5 mm, its centre of mass
at ~32 mm, swung during the carry and landed 26 mm off along the pads). With the margin set, only heights at least that far above the profile's
centre of mass (uniform solid of revolution: a weighted base only lowers it) are candidates."""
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


def profile_samples(pset, typ, convention="team"):
    """(z, r) in metres of the slice radii. convention="team" (REAL measured profiles): slice k is [dz k, dz (k + 1)] and its radius sits at its LOWER edge; convention="sim" (the simulator's own piece meshes,
    `pieces.profile_points`): the same radii sit at slice MID-heights. The team convention: slice k is [dz k, dz (k + 1)] and its radius sits at its LOWER edge z = dz k, so the segment from sample k to k + 1 is the slice's slope
    ("30-35 mm is -14.1 deg" for the queen). The sim's `pieces.profile_points` puts the same radii at slice mid-heights (+2.5 mm); the real queen slipped at a TCP height of 30 mm, which only the lower-edge convention
    explains (a contact [27.5, 32.5] touches the 30-35 mm drop), so this module uses the lower-edge convention for the real arm."""
    from ik_chess.geometry import PIECE_SETS
    p = PIECE_SETS[pset][typ]
    r = np.array(p["r"], float) * 1e-3
    dz = p.get("dz", 0.005)
    z = (np.arange(len(r)) + (0.5 if convention == "sim" else 0.0)) * dz
    return list(zip(z.tolist(), r.tolist())), float(p["h"])


def segment_slopes(pts):
    """Sample-to-sample segment slopes (deg): [(z0, z1, slope)]."""
    z = np.array([p[0] for p in pts], float)
    r = np.array([p[1] for p in pts], float)
    return [(float(z[i]), float(z[i + 1]), float(np.degrees(np.arctan((r[i + 1] - r[i]) / max(z[i + 1] - z[i], 1e-9))))) for i in range(len(z) - 1)]


def overlap_slope(segs, lo, hi, eps=1e-4):
    """Steepest |slope| of any segment the contact [lo, hi] overlaps by more than eps (touching an end point is not overlap)."""
    return max([abs(sl) for z0, z1, sl in segs if z1 > lo + eps and z0 < hi - eps] + [0.0])


PREFER_HIGH = ("king",)               # grip the HIGHEST flat band: the jaws then sit above the (shorter) neighbours. Reach agent, 64 of 64 squares: king 37.5 mm -> pad margin >= 4.08 mm, neighbour >= 9.6 mm; 27.5 mm -> neighbour about 2-4 mm
MAX_Z_FRAC = {"knight": 0.6}          # the knight is grasped on its round body, never on the head (not round)
COM_EXEMPT = ("knight",)              # the centre-of-mass rule does not apply: the knight is gripped on its base collar by design (MAX_Z_FRAC), and its lathe profile says nothing about the head's mass


def com_height(pts, h_m):
    """Height (m) of the centre of mass of the solid of revolution through the profile samples (piecewise linear, the top sample's radius up to h): uniform density."""
    z = np.array([p[0] for p in pts] + [max(h_m, pts[-1][0])], float)
    r = np.array([p[1] for p in pts] + [pts[-1][1]], float)
    zz = np.linspace(0.0, z[-1], 2001)
    a = np.interp(zz, z, r) ** 2
    return float((a * zz).sum() / a.sum())


def choose_height(pts, h_m, preferred_m, pad_extent_mm=4.0, max_slope_deg=8.0, z_lo_mm=3.0, max_z_frac=1.0, prefer_high=False, z_min_m=None):
    """The pad contact [c - e/2, c + e/2] must overlap no segment steeper than `max_slope_deg`. Feasible centres form runs (flat bands); the height is the CENTRE of the run nearest the preferred height (a slice boundary
    is a slope change: never centre on one). If nothing is feasible: the least steep centre nearest the preferred height (ok False). `z_min_m`: no centre below it (the centre-of-mass rule), unless the piece
    has no room above it at all. Returns (height_m, steepest overlapped segment deg, ok)."""
    segs = segment_slopes(pts)
    e = pad_extent_mm / 1000.0
    top = min(h_m * max_z_frac, float(pts[-1][0]))          # no contact above the last measured sample: there the profile is UNKNOWN (no segment = falsely 'flat'); reach agent's repro: queen at 47.5 mm
    cands = np.arange(z_lo_mm / 1000.0 + e / 2, top - e / 2 + 1e-9, 0.00025)
    if z_min_m is not None and (cands >= z_min_m - 1e-9).any():
        cands = cands[cands >= z_min_m - 1e-9]               # the same grid, cut below: a band wholly above the cut keeps its exact centre
    if not len(cands):
        return float(preferred_m), float("nan"), False
    sl = np.array([overlap_slope(segs, c - e / 2, c + e / 2) for c in cands])
    ok = sl < max_slope_deg
    if ok.any():
        idx = np.flatnonzero(ok)
        runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
        centres = [0.5 * (cands[r[0]] + cands[r[-1]]) for r in runs]
        k = int(np.argmax(centres)) if prefer_high else int(np.argmin([abs(c - preferred_m) for c in centres]))
        c = centres[k]
        j = int(np.argmin(np.abs(cands - c)))
        return float(c), float(sl[j]), True
    best = sl.min()
    near = np.flatnonzero(sl <= best + 1.5)
    i = near[int(np.argmin(np.abs(cands[near] - preferred_m)))]
    return float(cands[i]), float(sl[i]), False


def choose_all(pset, preferred, pad_extent_mm=4.0, max_slope_deg=8.0, mu=0.3, convention="team", prefer_high=PREFER_HIGH, min_above_com_mm=None):
    """-> {type: dict(height_m, slope_deg, ok, friction_margin_deg, preferred_m, preferred_slope_deg, com_m)}. `preferred`: {type: TCP height (m) the planner would use}. friction_margin = atan(mu) - slope.
    `min_above_com_mm`: the centre-of-mass rule (module doc); None = off."""
    out = {}
    fa = float(np.degrees(np.arctan(mu)))
    for t, pref in preferred.items():
        pts, h_m = profile_samples(pset, t, convention)
        segs = segment_slopes(pts)
        com = com_height(pts, h_m)
        z_min = None if (min_above_com_mm is None or t in COM_EXEMPT) else com + float(min_above_com_mm) / 1000.0
        h, sl, ok = choose_height(pts, h_m, pref, pad_extent_mm, max_slope_deg, max_z_frac=MAX_Z_FRAC.get(t, 1.0), prefer_high=t in prefer_high, z_min_m=z_min)
        out[t] = dict(height_m=h, slope_deg=sl, ok=ok, friction_margin_deg=fa - sl, preferred_m=pref,
                      preferred_slope_deg=overlap_slope(segs, pref - pad_extent_mm / 2000.0, pref + pad_extent_mm / 2000.0),
                      contact_m=(h - pad_extent_mm / 2000.0, h + pad_extent_mm / 2000.0), com_m=com)
    return out


def _table_path():
    from pathlib import Path
    return Path(__file__).resolve().parent / "assets" / "sim_grasp_heights.json"


def load_sim_table(path=None):
    """The MEASURED sim grasp heights (assets/sim_grasp_heights.json, written by `python -m simtest.band_table` from the band sweeps of ik_chess/simtest/band.py): {set: {type: {height_mm, lo_mm, hi_mm, width_mm,
    slope_flat, flagged, reason, n_yaws}}}. Each height is the centre of the WIDEST contiguous band of TCP heights at which grasp, lift/carry and release succeed in the sim in both directions at every swept yaw.
    SIM ONLY: the real runner (real.twin) chooses with the team convention from the measured profiles and never reads this file. Read per call (no module state)."""
    import json
    p = path or _table_path()
    return {k: v for k, v in json.load(open(p)).items() if not k.startswith("_")} if p.exists() else {}


GENERIC_PAWN_FRAC = 0.41      # sets with no measured table entry: never above this fraction of a pawn's height (the planner's table height is on the HEAD of a real-size pawn: #188). Interim until the profile+pad model replaces it.


def table_key(pset, mu):
    """Section of the measured table for a set at pad friction mu: the default 0.3 is the bare set name, other values 'set@mu0.8'."""
    pset = "measured" if str(pset).startswith("measured_") else pset          # the team's measured set is registered under a name carrying a hash of its profiles
    return pset if mu is None or abs(float(mu) - 0.3) < 1e-6 else f"{pset}@mu{float(mu):g}"


def sim_overrides(pset, table, kripner="kripner", pad_extent_mm=4.0, max_slope_deg=8.0, collar_m=0.013, max_shift_mm=8.0):
    """Per-type grasp heights (TCP height above the piece base, m) for a SIMULATED real-size set, chosen from its radius profile with the simulator's convention (radii at slice mid-heights). `table` is the planner's
    GRASP_H (tuned on the kripner set): its height scaled to this set is each type's PREFERRED height (the knight's collar offset removed). Types whose profile cannot give a flat band within `max_shift_mm` of the tuned height keep the table height."""
    from .geometry import PIECE_SETS
    kr, ps = PIECE_SETS[kripner], PIECE_SETS[pset]
    pref = {}
    for t in kr:
        g = table[t] * ps[t]["h"] / kr[t]["h"]
        pref[t] = g - (collar_m if t == "knight" else 0.0)
    pref["pawn"] = min(pref["pawn"], GENERIC_PAWN_FRAC * ps["pawn"]["h"])          # the table (tuned on pieces scaled up 1.84x) is on the HEAD of a real-size pawn (#188)
    rep = choose_all(pset, pref, pad_extent_mm, max_slope_deg, convention="sim", prefer_high=())          # PREFER_HIGH (the real king) is a real-piece finding, not for simulated sets
    out = {t: r["height_m"] for t, r in rep.items() if r["ok"] and abs(r["height_m"] - pref[t]) * 1000.0 <= max_shift_mm}
    out.setdefault("pawn", pref["pawn"])          # no trusted flat band: a pawn must still not fall back to the table height (its head)
    tab = load_sim_table()
    from .scene import jaw_mu
    for t, e in {**tab.get(pset, {}), **tab.get(table_key(pset, jaw_mu()), {})}.items():          # MEASURED heights win (band centres from executed grasp, lift and release sweeps); a section for this pad friction overrides the mu 0.3 default
        if e.get("height_mm") is not None:
            out[t] = e["height_mm"] / 1000.0
    return out          # a band far from the tuned height is not trusted: that type keeps the table
