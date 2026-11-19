"""Realistically dimensioned chess-piece set library (data in assets/piece_sets.json, see docs/PIECE_SETS.md).

Each set is a published height / base diameter (/ mass) per piece type plus the board square the set is meant for.
Shapes: the CC0 Poly Haven Staunton meshes (assets/piece_set_meshes) are warped per piece to the set's height and base/crown
widths (a radial factor that depends on normalised height), so the collision profile and the visual stay consistent; the
non-Staunton designs are procedural lathe profiles. Collision = a ladder of convex frusta every DZ_REAL (4 mm) of height, the
knight = convex hulls of horizontal slabs of the warped mesh (the planner's existing approach).

Integration with the planner is only through the registry: `register(PIECE_SETS)` (called from geometry.py) adds profiles in the
planner's native units (real size / s, s = set square / 30.9 mm, which is what `layout_for` uses as piece_scale), and
`pieces.write_meshes` calls `apply_meshes` for these sets. `layout_for_set(name, arm)` builds the matching layout.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

ASSETS = Path(__file__).resolve().parent / "assets"
SPECS_JSON = ASSETS / "piece_sets.json"
MESH_DIR = ASSETS / "piece_set_meshes"
KRIPNER_SQUARE = 0.0309          # the planner's native piece scale: profiles are "real size / (square / 30.9 mm)"
DZ_REAL = 0.004                  # collision slice height (m); the planner's default is 5 mm native
LETTERS = "KQRBNP"
NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}
DENSITY = {"wood": 0.80e3, "plastic": 0.45e3, "weighted": 1.1e3}   # kg/m3 of the solid lathe volume, only used when a mass is not published (ESTIMATED)


def load_specs() -> dict:
    if not SPECS_JSON.exists():
        return {}
    return {k: v for k, v in json.load(open(SPECS_JSON)).items() if not k.startswith("_")}


SPECS = load_specs()


def set_square(name: str) -> float:
    return SPECS[name]["square_mm"] * 1e-3


def native_scale(name: str) -> float:
    return set_square(name) / KRIPNER_SQUARE


# ---------------------------------------------------------------------------------------------------------------- templates
_TPL: dict = {}


def _template(typ: str):
    """Normalised Poly Haven mesh (height 1, base axis at the origin, knight head along +x) and its radial profile r_t(zn) (zn in 0..1)."""
    if typ in _TPL:
        return _TPL[typ]
    import trimesh
    m = trimesh.load(MESH_DIR / f"polyhaven_staunton_{typ[0].upper() if len(typ) == 1 else {'king':'K','queen':'Q','rook':'R','bishop':'B','knight':'N','pawn':'P'}[typ]}0.obj", force="mesh")
    v = np.asarray(m.vertices, float).copy()
    v[:, 2] -= v[:, 2].min()
    v /= v[:, 2].max()
    base = v[v[:, 2] < 0.05]
    v[:, 0] -= base[:, 0].mean()
    v[:, 1] -= base[:, 1].mean()
    if typ == "knight":
        top = v[v[:, 2] > 0.5]
        phi = np.arctan2(top[:, 1].mean(), top[:, 0].mean())
        c, s = np.cos(-phi), np.sin(-phi)
        v[:, 0], v[:, 1] = c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1]
    m = trimesh.Trimesh(v, m.faces, process=False)
    zs = np.linspace(0.0, 1.0, 201)
    r = np.zeros_like(zs)
    for i, z in enumerate(zs):
        zc = min(max(z, 0.002), 0.998)
        sec = m.section(plane_origin=[0, 0, zc], plane_normal=[0, 0, 1])
        r[i] = np.linalg.norm(sec.vertices[:, :2], axis=1).max() if sec is not None else (r[i - 1] if i else 0.2)
    _TPL[typ] = (m, zs, r)
    return _TPL[typ]


_CROWN_START = {"K": 0.78, "Q": 0.80, "R": 0.80, "B": 0.62, "N": 0.6, "P": 0.62}


def _warp_params(spec: dict, L: str):
    """Dimensionless radial factors (relative to an isotropic scale by h): beta at the base, gamma at the crown. u(zn) blends them."""
    p = spec["pieces"][L]
    m, zs, r = _template(NAMES[L])
    h = p["h"] * 1e-3
    r_base = r[zs < 0.04].max()
    beta = (p["base"] * 1e-3 / 2) / (r_base * h)
    cz = _CROWN_START[L]
    r_crown = r[zs >= cz].max()
    gamma = (p["crown"] * 1e-3 / 2) / (r_crown * h) if p.get("crown") else beta
    return beta, gamma


def _u(zn, beta, gamma):
    t = np.clip((np.asarray(zn, float) - 0.2) / 0.5, 0, 1)
    t = t * t * (3 - 2 * t)
    return beta + (gamma - beta) * t


# ---------------------------------------------------------------------------------------------------------------- profiles
def _lathe_polyline(spec: dict, L: str):
    """For procedural (non-Staunton) designs: list of (z_mm, r_mm) control points from spec['pieces'][L]['profile'] as
    (z / h, r / (base_d / 2)) pairs scaled to the piece's h and base."""
    p = spec["pieces"][L]
    h, R = p["h"], p["base"] / 2
    return [(zn * h, rn * R) for zn, rn in p["profile"]]


def _radius_profile_real(spec: dict, L: str):
    """-> (h_m, dz_m, r_m[]) real-size slice radii at slice mid-heights."""
    p = spec["pieces"][L]
    h = p["h"] * 1e-3
    n = max(3, int(round(h / DZ_REAL)))
    dz = h / n
    zc = (np.arange(n) + 0.5) * dz
    if "profile" in p:
        pl = np.array(_lathe_polyline(spec, L)) * 1e-3
        r = np.interp(zc, pl[:, 0], pl[:, 1])
    else:
        beta, gamma = _warp_params(spec, L)
        m, zs, rt = _template(NAMES[L])
        zn = zc / h
        r = np.interp(zn, zs, rt) * h * _u(zn, beta, gamma)
    return h, dz, r


def _solid_volume(h, dz, r):
    return float(np.sum(np.pi * r ** 2 * dz))


COUNTS = dict(K=2, Q=4, R=4, B=4, N=4, P=16)       # 32 pieces + the 2 spare queens


def _raw_mass(spec, L):
    h, dz, r = _radius_profile_real(spec, L)
    dens = DENSITY["weighted"] if spec.get("weighted") else DENSITY.get(spec.get("material_class", "wood"), DENSITY["wood"])
    return dens * _solid_volume(h, dz, r) * (0.62 if L == "N" else 1.0)       # knight: the head is far from solid


def piece_mass_kg(spec: dict, L: str) -> float:
    """Published per-piece mass if any; else the published set mass spread by solid volume over the 34 pieces; else a material density x volume (ESTIMATED)."""
    p = spec["pieces"][L]
    if p.get("mass_g"):
        return p["mass_g"] * 1e-3
    if spec.get("set_mass_g"):
        tot = sum(COUNTS[l] * _raw_mass(spec, l) for l in LETTERS)
        return _raw_mass(spec, L) * spec["set_mass_g"] * 1e-3 / tot
    return _raw_mass(spec, L)


def profiles_native(name: str) -> dict:
    """The planner's PIECE_SETS entry: {typ: dict(h, mass, r[mm], dz)} in native units (real / s)."""
    spec = SPECS[name]
    s = native_scale(name)
    out = {}
    for L in LETTERS:
        h, dz, r = _radius_profile_real(spec, L)
        out[NAMES[L]] = dict(h=h / s, mass=piece_mass_kg(spec, L) / s ** 3, r=[float(x * 1e3 / s) for x in r], dz=dz / s)
    return out


def register(piece_sets: dict, king_heights: dict | None = None):
    for name in SPECS:
        piece_sets[name] = profiles_native(name)
        if king_heights is not None:
            king_heights[name] = SPECS[name]["pieces"]["K"]["h"] * 1e-3


def is_custom(pset: str) -> bool:
    return pset in SPECS


def spec_hash(pset: str) -> str:
    return hashlib.md5(json.dumps(SPECS[pset], sort_keys=True).encode()).hexdigest()[:10]


def ensure_fresh(cache: Path, pset: str):
    """Delete cached meshes of this set when its spec (or this module's shape code) changed."""
    cache.mkdir(parents=True, exist_ok=True)
    tag = cache / f"{pset}.hash"
    want = spec_hash(pset) + "-v2"
    if tag.exists() and tag.read_text() == want:
        return
    for f in cache.glob(f"{pset}_*.obj"):
        f.unlink()
    tag.write_text(want)


# ---------------------------------------------------------------------------------------------------------------- meshes
def _warped_mesh(spec: dict, L: str, scale: float, h_native: float):
    """Poly Haven mesh warped to the piece: z * h, xy * h * u(zn); `scale` = layout.piece_scale, h_native the registered height."""
    m, zs, r = _template(NAMES[L])
    beta, gamma = _warp_params(spec, L)
    v = np.asarray(m.vertices, float).copy()
    h = h_native * scale
    u = _u(v[:, 2], beta, gamma)
    v[:, 0] *= h * u
    v[:, 1] *= h * u
    v[:, 2] *= h
    return v, np.asarray(m.faces)


def apply_meshes(out: dict, cache: Path, scale: float, pset: str):
    """Replace the lathe visual of Staunton-family sets by the warped mesh, and the knight's collision by slab hulls."""
    import trimesh
    from .geometry import PIECE_SETS
    spec = SPECS[pset]
    for L in LETTERS:
        typ = NAMES[L]
        if "profile" in spec["pieces"][L] and L != "N":
            continue                                              # procedural design: lathe visual + frustum collision as is
        if spec["pieces"][L].get("shape") == "box_knight":
            v, f = _box_knight(spec, L, scale)
        else:
            v, f = _warped_mesh(spec, L, scale, PIECE_SETS[pset][typ]["h"])
        dst = cache / f"{pset}_{typ}_s{scale:.3f}_realvis.obj"
        if not dst.exists():
            trimesh.Trimesh(v, f, process=False).export(dst)
        out[typ]["visual"] = dst
        if typ == "knight":
            existing = sorted(cache.glob(f"{pset}_knight_s{scale:.3f}_hull*.obj"))
            if not existing:
                h = DZ_REAL
                n = int(np.ceil(v[:, 2].max() / h))
                for i in range(n):
                    sel = v[(v[:, 2] >= i * h - 0.2 * h) & (v[:, 2] <= (i + 1) * h + 0.2 * h)]
                    if len(sel) >= 6:
                        trimesh.convex.convex_hull(sel).export(cache / f"{pset}_knight_s{scale:.3f}_hull{i}.obj")
            out[typ]["parts"] = sorted(cache.glob(f"{pset}_knight_s{scale:.3f}_hull*.obj"), key=lambda q: int(q.stem.split("hull")[1]))
    return out


def _box_knight(spec, L, scale):
    raise NotImplementedError


# ---------------------------------------------------------------------------------------------------------------- layout
def layout_for_set(name: str, arm="long", square_mm: float | None = None, border: float = 0.025, two_robots: bool = True, **kw):
    """The layout for this set on its matching board (or `square_mm` instead, keeping the set's real size), with the long arm's
    pan axis at layout.py recommended_gap(border) from the board."""
    import sys
    from .geometry import layout_for
    from .scene import ARMS_DIR, arm_name
    sq = set_square(name) if square_mm is None else square_mm * 1e-3
    an = arm_name(arm)
    if "near_gap" not in kw and an.startswith("ext:") and sum(float(x) for x in an[4:].split(",")) >= 250:
        sys.path.insert(0, str(ARMS_DIR.parents[1]))
        from robot.arms.layout import recommended_gap
        kw["near_gap"] = recommended_gap(border * 1e3) * 1e-3
    L = layout_for(sq, arm, border=border, two_robots=two_robots, piece_set=name, **kw)
    return L.with_(piece_scale=native_scale(name))


def ground_truth(name: str) -> dict:
    """Machine-readable exact dimensions and profile of a set (real metres), for the metrology / estimation code: per piece
    height, base diameter, slice radii at mid-heights (dz), mass, plus the square and provenance status."""
    spec = SPECS[name]
    out = dict(name=name, square_m=set_square(name), native_scale=native_scale(name), design=spec["design"], source=spec["source"], pieces={})
    for L in LETTERS:
        h, dz, r = _radius_profile_real(spec, L)
        p = spec["pieces"][L]
        out["pieces"][L] = dict(type=NAMES[L], height_m=h, base_diameter_m=p["base"] * 1e-3, max_diameter_m=float(2 * r.max()),
                                mass_kg=piece_mass_kg(spec, L), dz_m=dz, slice_radii_m=[float(x) for x in r], status=p.get("status"))
    return out


def export_ground_truth(path):
    json.dump({n: ground_truth(n) for n in SPECS}, open(path, "w"), indent=1)
