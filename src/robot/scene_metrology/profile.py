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

SIGMA_CAL = {"a": 2.0, "b": 0.5}          # mm; replaced by the bench calibration (calibrate_sigma in metrology_eval.py)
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
    cal_sig = {n: float(np.hypot(cal["a"] * s, cal["b"])) for n, s in zip(names, sig)}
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
    return cal_sig, np.hypot(cal["a"] * ss, cal["b"])


def piece_entry(fit: PC.Fit, letter, n_obs=None, cal=SIGMA_CAL):
    h, r = fit.params[letter]
    sig, ssl = sigma_of(fit, letter, cal)
    dz, zm, rsl = _slices(h, r)
    feat = _features(np.r_[h, r], letter)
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
        sq = {fit.pieces[i].square: dict(deg=float(np.degrees(fit.phi[i]) % 360.0), sigma=float(min(np.degrees(max(fit.phi_sigma.get(i, 1.0), 0.02)) * cal["a"], 180.0)))
              for i in fit.types["N"]}
        e.update(head_length=hd[0] * 1e-3, head_length_sigma=hs[0] * 1e-3, head_half_width=hd[1] * 1e-3, head_z0=hd[2] * 1e-3, head_z1=min(hd[3], h) * 1e-3,
                 head_dir_deg_default=0.0, head_dir_sigma_deg=float(np.median([v["sigma"] for v in sq.values()])) if sq else 180.0, head_dir_by_square=sq,
                 has_head_orientation=True, note="knight = lathe body + head box (length from the axis, half-width, z range); heading per start square in the robot frame (deg, CCW from the robot-frame +x axis)")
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
    prof = dict(schema="scene_profile/1", units="metres", frame="robot_base (z up, table z = 0)",
                meta=dict(source=source, method="silhouette fit + board metrology", n_obs=dict(views=len(info["views"])), timestamp=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                          sep=info.get("sep")),
                board=dict(square=bm.square_mm * 1e-3, square_sigma=max(sq_sig, 0.15) * 1e-3 * 1.0,
                           border=None if border is None else border * 1e-3, border_sigma=bsig * 1e-3, border_lip=0.0,
                           thickness=None if bm.thickness_mm is None else bm.thickness_mm * 1e-3, thickness_sigma=tsig * 1e-3,
                           top_z=bm.top_surface_z_mm * 1e-3, top_z_sigma=max(bm.z_sigma_mm, 0.5) * 1e-3,
                           pose=dict(x=cen[0], y=cen[1], yaw_deg=bm.yaw_deg, sigma_xy=0.002, sigma_yaw_deg=0.3),
                           corners_mm=bm.corners_mm, files_dir=bm.files_dir, ranks_dir=bm.ranks_dir),
                pieces={})
    for t in PC.LETTERS:
        if t in fit.params:
            prof["pieces"][t] = piece_entry(fit, t, cal=cal)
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


def placement_advice(bm, reach=None, king_h_mm=None, pan_axis_xy_mm=(0.0, 38.8)):
    """Is the board inside the arm's reach window for its MEASURED size and border? The gap is the distance along the robot's forward axis
    (+y) from the pan axis to the nearest playing-area edge. Returns advice incl. 'move_toward_robot_mm' (negative = away)."""
    border = bm.border_mm if bm.border_mm is not None else 50.0           # unknown border: plan for the widest common one
    (lo, hi), src = reach_window(bm.square_mm, border, king_h_mm) if reach is None else (reach, "given")
    if lo is None:
        return dict(in_reach_window=False, window_mm=None, window_source=src, border_assumed=bm.border_mm is None, move_toward_robot_mm=None, note="no gap works for this board and king height with the long arm")
    ys = [p[1] for p in bm.corners_mm.values()]
    gap = min(ys) - pan_axis_xy_mm[1]
    xc = float(bm.center_mm[0]) - pan_axis_xy_mm[0]
    if gap < lo:
        mv, msg = -(lo - gap), f"move the board {lo - gap:.0f} mm AWAY from the robot"
    elif gap > hi:
        mv, msg = gap - hi, f"move the board {gap - hi:.0f} mm TOWARD the robot"
    else:
        mv, msg = 0.0, "board is inside the reach window"
    lat = f"; shift it {abs(xc):.0f} mm sideways to centre it on the arm" if abs(xc) > 15 else ""
    yaw = bm.yaw_deg % 90.0
    yaw = min(yaw, 90 - yaw)
    return dict(in_reach_window=bool(lo <= gap <= hi), gap_mm=float(gap), window_mm=[float(lo), float(hi)], window_source=src, border_assumed=bm.border_mm is None,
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


def inflate(profile, k=2.0):
    """Planning-safe copy: every slice radius + k * its sigma, every height + k * sigma (clearance margins grow with uncertainty)."""
    import copy
    q = copy.deepcopy(profile)
    for p in q["pieces"].values():
        p["profile"] = [[z, r + k * s] for (z, r), s in zip(p["profile"], p["r_sigma"])]
        p["height"] += k * p["height_sigma"]
    return q


def save(profile, path):
    def default(o):
        return o.tolist() if hasattr(o, "tolist") else float(o)
    with open(path, "w") as f:
        json.dump(profile, f, indent=1, default=default)
