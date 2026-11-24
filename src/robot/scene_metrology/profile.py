"""scene_profile.json: what the planner consumes (schema agreed with the IK agent, see docs/scene_metrology.md).

All lengths in metres. Board: square, border, thickness, surface height, pose, each with a sigma. Pieces per type letter (K Q R B N P):
height, base / max / crown radius, the radius profile on 5 mm slices from the base (the planner's PIECE_SETS format) with a sigma per
slice, a recommended extra clearance (`margin`), king cross and knight head fields. Also `placement_advice` (is the board inside the
arm's reach window for its measured size and border; if not, how far to move it).

Uncertainty: the Gauss-Newton sigma of the silhouette fit, inflated by the calibration found in the bench (`SIGMA_CAL`: sigma_total^2 =
(a * sigma_fit)^2 + b^2, fitted on the training half of the sim bench and checked on the held-out half; see docs/scene_metrology.md)."""
from __future__ import annotations

import json
import time

import numpy as np

from . import pieces as PC

def _load_floors():
    """sigma_total(dim, type)^2 = sigma_fit^2 + floor(dim, type)^2; the floors come from the sim bench (ik_chess/scripts/metrology_report.py writes sigma_floors.json,
    copy it to src/robot/scene_metrology/sigma_floors.json). Without it: a conservative 2 mm."""
    import pathlib
    p = pathlib.Path(__file__).resolve().parent / "sigma_floors.json"
    return json.load(open(p)) if p.exists() else {}


FLOORS = _load_floors()


def _load_bias():
    """Systematic offsets of the pipeline per (dimension, type): mean error over the sim bench (bias.json from metrology_report.py). They are subtracted from
    the heights and radii of the profile (a measuring instrument calibrated once against known pieces); {} = no correction."""
    import pathlib
    p = pathlib.Path(__file__).resolve().parent / "bias.json"
    return json.load(open(p)) if p.exists() else {}


BIAS = _load_bias()
SIGMA_CAL = {"a": 1.0, "b": 2.0}          # fallback when a (dimension, type) has no floor
DZ = 5.0
NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}
DENSITY = 0.55e3                           # kg/m3 of the solid volume, ESTIMATED (only the planner's inertia uses it)


def _fn_profile(h, r):
    zs, rs = PC.profile_zr(h, r)
    return zs, rs


def _slices(h, r):
    n = max(3, int(round(h / DZ)))
    dz = h / n
    zm = (np.arange(n) + 0.5) * dz
    zs, rs = _fn_profile(h, r)
    return dz, zm, np.interp(zm, zs, rs)


def _crown(h, r, letter):
    zs, rs = _fn_profile(h, r)
    zz = np.linspace(0, h, 200)
    rr = np.interp(zz, zs, rs)
    up = zz >= 0.62 * h if letter in "KQ" else zz >= 0.7 * h
    return float(rr[up].max())


def _features(x, letter):
    """Scalar functionals of the parameter vector x = [h, r nodes]."""
    h, r = x[0], x[1:]
    zs, rs = _fn_profile(h, r)
    zz = np.linspace(0, h, 200)
    rr = np.interp(zz, zs, rs)
    f = dict(height=h, base_radius=float(np.interp(2.5, zs, rs)), max_radius=float(rr.max()), crown_radius=_crown(h, r, letter))
    return f


def sigma_of(fit: PC.Fit, letter, cal=SIGMA_CAL):
    """Calibrated sigma (mm) of height, base radius, max radius, crown radius, and of the radius at each 5 mm slice."""
    h, r = fit.params[letter]
    x0 = np.r_[h, r]
    C = fit.covariance(letter)
    head_C = C[1 + PC.NODES:, 1 + PC.NODES:] if letter == "N" else None
    C = C[:1 + PC.NODES, :1 + PC.NODES]
    names = ["height", "base_radius", "max_radius", "crown_radius"]
    f0 = _features(x0, letter)
    G = np.zeros((len(names), len(x0)))
    for j in range(len(x0)):
        y = x0.copy()
        y[j] += 0.5
        fj = _features(y, letter)
        G[:, j] = [(fj[n] - f0[n]) / 0.5 for n in names]
    sig = np.sqrt(np.clip(np.einsum("ij,jk,ik->i", G, C, G), 0, None))
    cal_sig = {n: float(np.hypot(cal["a"] * s, FLOORS.get(n, {}).get(letter, cal["b"]))) for n, s in zip(names, sig)}
    dz, zm, rsl = _slices(h, r)
    Gs = np.zeros((len(zm), len(x0)))
    for j in range(len(x0)):
        y = x0.copy()
        y[j] += 0.5
        _, _, ry = _slices(h, y[1:]) if False else (None, None, None)
        zs, rs = _fn_profile(y[0], y[1:])
        Gs[:, j] = (np.interp(zm, zs, rs) - rsl) / 0.5
    ss = np.sqrt(np.clip(np.einsum("ij,jk,ik->i", Gs, C, Gs), 0, None))
    if head_C is not None:
        cal_sig["head"] = [float(np.hypot(cal["a"] * np.sqrt(max(v, 0)), cal["b"])) for v in np.diag(head_C)]
    return cal_sig, np.hypot(cal["a"] * ss, FLOORS.get("max_radius", {}).get(letter, cal["b"]))


def piece_entry(fit: PC.Fit, letter, n_obs=None, cal=SIGMA_CAL):
    h, r = fit.params[letter]
    sig, ssl = sigma_of(fit, letter, cal)
    dz, zm, rsl = _slices(h, r)
    feat = _features(np.r_[h, r], letter)
    if letter == "N":                                   # the head is a separate box in the fit: export the ENVELOPE (every slice in the head's z range reaches the head tip), conservative
        hd = fit.head
        rsl = np.where((zm >= hd[2]) & (zm <= min(hd[3], h)), np.maximum(rsl, hd[0]), rsl)
        feat = dict(feat, max_radius=max(feat["max_radius"], float(hd[0])), crown_radius=max(feat["crown_radius"], float(hd[0])))
    e = dict(height=h * 1e-3, height_sigma=sig["height"] * 1e-3, base_radius=feat["base_radius"] * 1e-3, base_radius_sigma=sig["base_radius"] * 1e-3,
             max_radius=feat["max_radius"] * 1e-3, max_radius_sigma=sig["max_radius"] * 1e-3,
             profile=[[float(z * 1e-3), float(v * 1e-3)] for z, v in zip(zm, rsl)], profile_dz=float(dz * 1e-3),
             r_sigma=[float(s * 1e-3) for s in ssl],
             margin=float(2.0 * max(sig["max_radius"], sig["crown_radius"]) * 1e-3), n_obs=n_obs or {}, has_head_orientation=False)
    if letter in "KQ":
        e.update(crown_radius=feat["crown_radius"] * 1e-3, crown_radius_sigma=sig["crown_radius"] * 1e-3)
    if letter == "K":
        zs, rs = _fn_profile(h, r)
        zz = np.linspace(0, h, 400)
        rr = np.interp(zz, zs, rs)
        up = (zz >= 0.55 * h) & (zz <= 0.95 * h)
        zc = zz[up][np.argmax(rr[up])]
        above = zz > zc
        thin = above & (rr < 0.55 * rr[up].max())
        z0 = float(zz[thin][0]) if thin.any() else float(h)
        e.update(cross_z0=z0 * 1e-3, cross_height=(h - z0) * 1e-3, cross_width=2 * float(rr[zz >= z0].max()) * 1e-3 if z0 < h else 0.0)
    if letter == "N":
        hd = fit.head
        hs = sig["head"]
        sq = {fit.pieces[i].square: dict(deg=float(np.degrees(fit.phi[i]) % 360.0), sigma=180.0) for i in fit.types["N"]}      # heading not measured: sigma 180
        hs = [float(np.hypot(x, 2.0)) for x in hs]          # head box: no bench floor yet, 2 mm
        e.update(head_length=hd[0] * 1e-3, head_length_sigma=hs[0] * 1e-3, head_half_width=hd[1] * 1e-3, head_z0=hd[2] * 1e-3, head_z1=min(hd[3], h) * 1e-3,
                 head_dir_deg_default=0.0, head_dir_by_square=sq,
                 has_head_orientation=False, head_dir_sigma_deg=180.0,
                 note="the exported `profile` is the knight ENVELOPE (slices in the head z-range reach the head tip). head_* describe the fitted head box; the heading is NOT trusted: the silhouette fit cannot yet tell front from back (180 deg flips), so treat the knight as a cylinder of the envelope radius")
    return e


def build_profile(info, reach=None, cal=SIGMA_CAL, source="overhead+diag"):
    bm = info["board"]
    fit = info["fit"]
    bi = info.get("board_info") or {}
    sq_sig = max(bm.square_sigma_mm, 0.05)
    border = bm.border_mm
    bsig = (bi.get("border") or {}).get("sigma_mm", 25.0)
    tsig = (bi.get("thickness") or {}).get("sigma_mm", 15.0)
    if not (bi.get("thickness") or {}).get("reliable", False):
        tsig = max(tsig, 6.0)                                   # wall edges not consistent (dark frame): the thickness is only a hint
    cen = np.array(bm.center_mm) * 1e-3
    prof = dict(schema="scene_profile/1", units="metres", frame="robot-0 frame: origin = the arm origin (the pan axis is 38.8 mm ahead on +y), z up, table z = 0",
                meta=dict(source=source, method="silhouette fit + board metrology", n_obs=dict(views=len(info["views"])), timestamp=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                          sep=info.get("sep")),
                board=dict(square=bm.square_mm * 1e-3, square_sigma=max(sq_sig, 0.15) * 1e-3 * 1.0,
                           border=None if border is None else border * 1e-3, border_sigma=bsig * 1e-3, border_lip=0.0,
                           thickness=None if bm.thickness_mm is None else bm.thickness_mm * 1e-3, thickness_sigma=tsig * 1e-3,
                           top_z=bm.top_surface_z_mm * 1e-3, top_z_sigma=max(bm.z_sigma_mm, 0.5) * 1e-3,
                           pose=dict(x=cen[0], y=cen[1], yaw_deg=bm.yaw_deg, sigma_xy=0.002, sigma_yaw_deg=0.3),
                           corners_mm=bm.corners_mm, files_dir=bm.files_dir, ranks_dir=bm.ranks_dir),
                pieces={})
    cons = bi.get("consistency")
    if cons is not None:
        b = prof["board"]
        b["geometry_status"] = cons["status"]
        b["geometry_checks"] = dict(reasons=cons["reasons"], z_candidates=cons["z_candidates_mm"])
        if cons["status"] != "ok":                                 # never a confident wrong number: drop the thickness, widen the height, hand over the fallback
            fb = cons["fallback"]
            b["board_geometry_uncertain"] = True
            b["thickness"], b["thickness_sigma"] = None, 15e-3
            b["top_z"], b["top_z_sigma"] = fb["top_z_mm"] * 1e-3, max((fb["z_range_mm"][1] - fb["z_range_mm"][0]) * 1e-3, 3e-3)
            if fb["border_mm"] is not None:
                b["border"], b["border_sigma"] = fb["border_mm"] * 1e-3, max(bsig, 6.0) * 1e-3
            b["fallback"] = dict(top_z=fb["top_z_mm"] * 1e-3, z_range=[x * 1e-3 for x in fb["z_range_mm"]], action=fb["action"])
        else:
            b["board_geometry_uncertain"] = False
    for t in PC.LETTERS:
        if t in fit.params:
            prof["pieces"][t] = piece_entry(fit, t, cal=cal)
    # corrections shipped with the code (sim bench): bench bias, king taller than queen (FIDE prior); sigmas = fit sigma + bench floors
    if BIAS:
        prof = apply_bias(prof)
    if "K" in prof["pieces"] and "Q" in prof["pieces"]:
        prof = king_floor(prof)
    prof["meta"]["corrections"] = dict(bias=bool(BIAS), king_floor=("K" in prof["pieces"] and "Q" in prof["pieces"]), floors=bool(FLOORS))
    prof["placement_advice"] = placement_advice(bm, reach, king_h_mm=prof["pieces"]["K"]["height"] * 1e3 if "K" in prof["pieces"] else None)
    return prof


# ------------------------------------------------------------------------------------------------ placement advice
def reach_window(square_mm, border_mm, king_h_mm=None, table_path=None):
    """((lo, hi), source): the pan-axis-to-playing-area gap window (mm) in which every square is graspable (<= 15 deg tilt), the castling carry
    and the clock/tray sites work with +-10 mm and +-1 deg margins. From the arm agent's board-size sweep (reach_windows.json, per square size x
    border x KING HEIGHT: a taller king needs more room at the near edge, so the measured king height matters) interpolated to the nearest grid
    point; falls back to layout.py (lo = near_gap(border), hi = recommended_gap + 15)."""
    import sys
    from pathlib import Path
    here = Path(__file__).resolve().parent
    p = Path(table_path) if table_path else here / "reach_windows.json"
    if p.exists():
        tab = json.load(open(p))["table"]
        s = min(tab, key=lambda k: abs(float(k) - square_mm))
        b = min(tab[s], key=lambda k: abs(float(k) - border_mm))
        hs = tab[s][b]
        hk = king_h_mm if king_h_mm is not None else float(sorted(hs, key=float)[len(hs) // 2])
        h = min(hs, key=lambda k: abs(float(k) - hk))
        if hs[h]:
            return tuple(hs[h]), f"board_sizes sweep (square {s}, border {b}, king {h} mm)"
        return (None, None), f"board_sizes sweep: no window for square {s}, border {b}, king {h} mm"
    sys.path.insert(0, str(here.parent / "arms"))
    from layout import near_gap, recommended_gap
    return (near_gap(border_mm), recommended_gap(border_mm) + 15.0), "layout.py"


def placement_advice(bm, reach=None, king_h_mm=None, pan_axis_xy_mm=(0.0, 38.8), tol_mm=5.0):
    """Is the board inside the arm's reach window for its MEASURED size and border? The gap is the distance along the robot's forward axis
    (+y) from the pan axis to the nearest playing-area edge. Returns advice incl. 'move_toward_robot_mm' (negative = away)."""
    border = bm.border_mm if bm.border_mm is not None else 50.0           # unknown border: plan for the widest common one
    (lo, hi), src = reach_window(bm.square_mm, border, king_h_mm) if reach is None else (reach, "given")
    if lo is None:
        return dict(in_reach_window=False, window_mm=None, window_source=src, border_assumed=bm.border_mm is None, move_toward_robot_mm=None, note="no gap works for this board and king height with the long arm")
    ys = [p[1] for p in bm.corners_mm.values()]
    gap = min(ys) - pan_axis_xy_mm[1]
    xc = float(bm.center_mm[0]) - pan_axis_xy_mm[0]
    # the measured gap itself has ~3-5 mm of calibration error (board frame vs arm frame): advise only beyond `tol_mm` of the window
    if gap < lo - tol_mm:
        mv, msg = -(lo - gap), f"move the board {lo - gap:.0f} mm AWAY from the robot"
    elif gap > hi + tol_mm:
        mv, msg = gap - hi, f"move the board {gap - hi:.0f} mm TOWARD the robot"
    else:
        mv, msg = 0.0, "board is inside the reach window" + (" (within the measurement tolerance of its edge)" if not lo <= gap <= hi else "")
    lat = f"; shift it {abs(xc):.0f} mm sideways to centre it on the arm" if abs(xc) > 15 else ""
    yaw = bm.yaw_deg % 90.0
    yaw = min(yaw, 90 - yaw)
    return dict(in_reach_window=bool(lo - tol_mm <= gap <= hi + tol_mm), tolerance_mm=tol_mm, gap_mm=float(gap), window_mm=[float(lo), float(hi)], window_source=src, border_assumed=bm.border_mm is None,
                move_toward_robot_mm=float(mv), lateral_offset_mm=float(xc), yaw_off_axis_deg=float(yaw), note=msg + lat)


# ------------------------------------------------------------------------------------------------ planner hook (ik_chess)
def to_piece_set(profile, native_scale=1.0):
    """-> (profiles, king_height_m) for ik_chess geometry.register_piece_set: {king|queen|...: dict(h metres, mass kg, r=[slice radii mm])}
    radii resampled on exactly 5 mm (real) slices from the base. `native_scale` = the layout's piece_scale: the planner multiplies native sizes by it
    (profiles are "real size / piece_scale", `dz` = the slice height in native units), so pass the scale the layout will use (1.0: real units)."""
    sc = native_scale
    out = {}
    for L, nm in NAMES.items():
        p = profile["pieces"][L]
        z = np.array([q[0] for q in p["profile"]]) * 1e3
        rr = np.array([q[1] for q in p["profile"]]) * 1e3
        h = p["height"] * 1e3
        n = int(np.ceil(h / 5.0 - 1e-6))
        zm = np.minimum((np.arange(n) + 0.5) * 5.0, h)
        r = np.interp(zm, z, rr)
        vol = float(np.sum(np.pi * (r * 1e-3) ** 2 * 5e-3))
        out[nm] = dict(h=h * 1e-3 / sc, mass=float(DENSITY * vol * (0.62 if L == "N" else 1.0)) / sc ** 3, r=[float(x) / sc for x in r], dz=0.005 / sc)
    return out, profile["pieces"]["K"]["height"]


def apply_bias(profile, bias=None):
    """Subtract the bench bias (bias.json: mean error per dimension and type, mm) from heights and slice radii of a scene_profile (metres). Returns a copy."""
    import copy
    bias = BIAS if bias is None else bias
    q = copy.deepcopy(profile)
    if q.get("meta", {}).get("bias_corrected"):
        return q                                     # already corrected (build_profile does it)
    for L, p in q["pieces"].items():
        bh = bias.get("height", {}).get(L, 0.0) * 1e-3
        br = bias.get("max_radius", {}).get(L, 0.0) * 1e-3
        p["height"] -= bh
        p["profile"] = [[z, max(r - br, 1e-3)] for z, r in p["profile"]]
        for k in ("base_radius", "max_radius", "crown_radius"):
            if k in p:
                p[k] -= br
    q["meta"] = dict(q.get("meta", {}), bias_corrected=bool(bias))
    return q


def apply_floors(profile, floors=None, fit_sigma_mm=0.4):
    """Replace the sigmas of a scene_profile by sigma_total = hypot(fit_sigma, floor(dim, type)) from the bench floors (sigma_floors.json)."""
    import copy
    fl = FLOORS if floors is None else floors
    q = copy.deepcopy(profile)
    for L, p in q["pieces"].items():
        f = lambda d: float(np.hypot(fit_sigma_mm, fl.get(d, {}).get(L, 2.0))) * 1e-3
        p["height_sigma"], p["base_radius_sigma"], p["max_radius_sigma"] = f("height"), f("base_radius"), f("max_radius")
        if "crown_radius_sigma" in p:
            p["crown_radius_sigma"] = f("crown_radius")
        p["r_sigma"] = [f("max_radius")] * len(p["profile"])
        p["margin"] = 2.0 * max(p["max_radius_sigma"], p.get("crown_radius_sigma", 0.0))
    return q


def knight_envelope(profile):
    """Idempotent: every knight slice inside the head's z range reaches the head tip (profiles written before the envelope export lacked it)."""
    import copy
    q = copy.deepcopy(profile)
    p = q["pieces"].get("N")
    if p and "head_length" in p:
        p["profile"] = [[z, max(r, p["head_length"]) if p["head_z0"] <= z <= p["head_z1"] else r] for z, r in p["profile"]]
        p["max_radius"] = max(p["max_radius"], p["head_length"])
        p["crown_radius"] = max(p.get("crown_radius", 0.0), p["head_length"])
        p["has_head_orientation"] = False
    return q


KING_OVER_QUEEN_MM = 7.0      # FIDE C.02: king 95, queen 85 mm; in the 11-set library the king is 8-15 mm taller than the queen


def king_floor(profile, margin_mm=KING_OVER_QUEEN_MM):
    """The king is always taller than the queen (FIDE; library gaps 8-15 mm): K height := max(K, Q + margin). The king's cross is 3 px wide at 1 px/mm and
    the fit sometimes loses it (95th percentile error 11-15 mm), the queen is far more robust. Extra slices (radius of the last one) cover the added height.
    On the bench this takes the worst king-height underestimate from -11 to -3 mm."""
    import copy
    q = copy.deepcopy(profile)
    K, Qn = q["pieces"].get("K"), q["pieces"].get("Q")
    if not K or not Qn:
        return q
    want = Qn["height"] + margin_mm * 1e-3
    K["height_sigma"] = 2.2e-3          # RMS error of max(K, Q + 7 mm) on the 22-scene bench (median 1.5, 95th 3.3, worst -3.0 mm)
    if K["height"] < want:
        dz = K["profile_dz"]
        z = K["profile"][-1][0]
        r = K["profile"][-1][1]
        while z + dz < want:
            z += dz
            K["profile"].append([z, r])
            K["r_sigma"].append(K["r_sigma"][-1])
        K["height"] = want
        K["king_height_from_queen_prior"] = True
    return q


def inflate(profile, k=2.0):
    """Planning-safe copy: every slice radius + k * its sigma, every height + k * sigma (clearance margins grow with uncertainty)."""
    import copy
    q = copy.deepcopy(profile)
    for p in q["pieces"].values():
        p["profile"] = [[z, r + k * s] for (z, r), s in zip(p["profile"], p["r_sigma"])]
        p["height"] += k * p["height_sigma"]
    return q


def jaw_opening(profile, letter, grip_height_m, k=2.1, margin_mm=2.0):
    """Jaw OPENING for grasping piece type `letter` from above, from the scene profile (bias-corrected point estimate + per-slice sigma).
    The jaws descend past EVERY slice from the piece top down to the grip height, so the opening must clear the widest of them (the crown!) at its
    upper bound, not the radius at the grip height:  gap_open = 2 * (max_{z >= grip} (r(z) + k * sigma(z)) + margin) with sigma(z) = max(r_sigma(z), crown_radius_sigma): the slices above the grip are the crown, whose bench floor is larger than the generic slice sigma. `margin_mm` is per side.
    The point estimate stays the source of the grip height and of the CLOSURE (`closure_radius_m` = radius at the grip height, as the planner's
    `spec()` takes it); an under-estimated crown otherwise closes the jaws onto the target's crown on the way down.
    -> dict(gap_open_m, closure_radius_m, descent_radius_upper_m, descent_radius_point_m, limiting_height_m)."""
    p = profile["pieces"][letter]
    z = np.array([q[0] for q in p["profile"]], float)
    r = np.array([q[1] for q in p["profile"]], float)
    sg = np.maximum(np.array(p["r_sigma"], float), float(p.get("crown_radius_sigma", 0.0)))
    h = float(p["height"])
    zs = np.unique(np.r_[z[z >= grip_height_m], grip_height_m, h])
    zs = zs[(zs >= grip_height_m) & (zs <= h)]
    up = np.interp(zs, z, r) + k * np.interp(zs, z, sg)
    pt = np.interp(zs, z, r)
    i = int(np.argmax(up))
    return dict(gap_open_m=float(2 * (up[i] + margin_mm * 1e-3)), closure_radius_m=float(np.interp(grip_height_m, z, r)), descent_radius_upper_m=float(up[i]),
                descent_radius_point_m=float(pt.max()), limiting_height_m=float(zs[i]))


def save(profile, path):
    def default(o):
        return o.tolist() if hasattr(o, "tolist") else float(o)
    with open(path, "w") as f:
        json.dump(profile, f, indent=1, default=default)


# ------------------------------------------------------------------------------------------------ wrist look trigger
NEED_MM = {"K": dict(height=3.0, crown_radius=1.0), "Q": dict(crown_radius=1.0), "R": dict(max_radius=1.0)}      # accuracy the planner needs (IK agent, castling analysis)


def wrist_needed(profile, k=2.0):
    """Types whose k*sigma exceeds what the planner needs: those get a wrist-camera close-up (method C). -> {type: [reason, ...]}."""
    out = {}
    for L, need in NEED_MM.items():
        p = profile["pieces"].get(L)
        if not p:
            continue
        for dim, tol in need.items():
            sig = p.get({"height": "height_sigma", "crown_radius": "crown_radius_sigma", "max_radius": "max_radius_sigma"}[dim] , None)
            if sig is None or k * sig * 1e3 > tol:
                out.setdefault(L, []).append(f"{dim}: {k} sigma = {'?' if sig is None else round(k * sig * 1e3, 1)} mm > {tol} mm")
    return out
