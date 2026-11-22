"""Staunton piece meshes from radial profiles (lathe). Collision = one convex frustum per 5 mm slice
(so the waist of a king or bishop is real, not filled by a convex hull); visual = a smooth lathe.
Parametrised by Layout.piece_scale. Meshes are written to a cache dir at scene build time."""
from __future__ import annotations

import os
from pathlib import Path

import numpy as np

from .geometry import MESH_SETS, PIECE_SETS

SEG = 28


def profile_points(typ: str, scale: float = 1.0, pset: str = "kripner"):
    """[(z, r)] polyline (m) from the base up: slice radii at slice mid-heights, flat base and cap."""
    p = PIECE_SETS[pset][typ]
    r = np.array(p["r"]) * 1e-3 * scale
    h = p["h"] * scale
    z = (np.arange(len(r)) + 0.5) * p.get("dz", 0.005) * scale
    z = np.minimum(z, h)
    pts = [(0.0, r[0])] + list(zip(z, r)) + [(h, r[-1])]
    # drop duplicate z
    out = [pts[0]]
    for a in pts[1:]:
        if a[0] > out[-1][0] + 1e-6:
            out.append(a)
    return out


def _ring(z, r):
    a = np.linspace(0, 2 * np.pi, SEG, endpoint=False)
    return np.stack([r * np.cos(a), r * np.sin(a), np.full_like(a, z)], 1)


def _write_obj(path: Path, v: np.ndarray, f: np.ndarray):
    with open(path, "w") as fh:
        for a in v:
            fh.write(f"v {a[0]:.6f} {a[1]:.6f} {a[2]:.6f}\n")
        for t in f:
            fh.write(f"f {t[0]+1} {t[1]+1} {t[2]+1}\n")


def _frustum(z0, r0, z1, r1):
    v = np.vstack([_ring(z0, max(r0, 1e-4)), _ring(z1, max(r1, 1e-4)), [[0, 0, z0]], [[0, 0, z1]]])
    n = SEG
    f = []
    for i in range(n):
        j = (i + 1) % n
        f += [[i, j, n + j], [i, n + j, n + i]]
        f += [[2 * n, j, i]]
        f += [[2 * n + 1, n + i, n + j]]
    return v, np.array(f)


def _lathe(pts, dz=0.001):
    """Smooth lathe: cosine-interpolated radius, 1 mm steps."""
    zs = np.array([p[0] for p in pts])
    rs = np.array([p[1] for p in pts])
    zz = np.arange(0, zs[-1] + 1e-9, dz)
    rr = np.interp(zz, zs, rs)
    k = 3
    rr = np.convolve(np.pad(rr, k, mode="edge"), np.ones(2 * k + 1) / (2 * k + 1), mode="valid")
    rings = [_ring(z, max(r, 1e-4)) for z, r in zip(zz, rr)]
    n = SEG
    v = np.vstack(rings + [[[0, 0, zz[0]]], [[0, 0, zz[-1]]]])
    f = []
    for k in range(len(rings) - 1):
        for i in range(n):
            j = (i + 1) % n
            a, b, c, d = k * n + i, k * n + j, (k + 1) * n + j, (k + 1) * n + i
            f += [[a, b, c], [a, c, d]]
    top, bot = len(rings) * n + 1, len(rings) * n
    for i in range(n):
        j = (i + 1) % n
        f += [[bot, j, i], [top, (len(rings) - 1) * n + i, (len(rings) - 1) * n + j]]
    return v, np.array(f)


def write_meshes(cache: Path, scale: float = 1.0, pset: str = "kripner") -> dict:
    """-> {typ: dict(visual=path, parts=[paths], height, mass)}; writes OBJs (idempotent)."""
    cache.mkdir(parents=True, exist_ok=True)
    from . import piece_sets as _ps
    if _ps.is_custom(pset):
        _ps.ensure_fresh(cache, pset)
    out = {}
    for typ in PIECE_SETS[pset]:
        pts = profile_points(typ, scale, pset)
        vis = cache / f"{pset}_{typ}_s{scale:.3f}_vis.obj"
        if not vis.exists():
            _write_obj(vis, *_lathe(pts))
        parts = []
        for i in range(len(pts) - 1):
            f = cache / f"{pset}_{typ}_s{scale:.3f}_c{i}.obj"
            if not f.exists():
                _write_obj(f, *_frustum(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]))
            parts.append(f)
        out[typ] = dict(visual=vis, parts=parts, height=PIECE_SETS[pset][typ]["h"] * scale,
                        mass=PIECE_SETS[pset][typ]["mass"] * scale ** 3, pts=pts)
    if pset in MESH_SETS:
        _mesh_visuals(out, cache, scale, pset)
    if _ps.is_custom(pset):
        _ps.apply_meshes(out, cache, scale, pset)
    return out


MESH_DIR = Path(os.environ.get("IK_PIECE_MESHES", "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/meshes/lib_staunton"))


def _mesh_visuals(out, cache, scale, pset):
    """Replace the lathe visual by the real Staunton mesh (if the OBJ library is present), upright, centred, scaled."""
    import json

    import trimesh
    info = json.load(open(Path(__file__).resolve().parent / "assets" / "mesh_profiles.json"))[pset]
    for t, typ in zip("KQRBNP", ("king", "queen", "rook", "bishop", "knight", "pawn")):
        src = MESH_DIR / f"{pset}_{t}0.obj"
        dst = cache / f"{pset}_{typ}_s{scale:.3f}_realvis.obj"
        if not src.exists():
            continue
        if not dst.exists() or (typ == "knight" and not (cache / f"{pset}_knight_s{scale:.3f}_hull0.obj").exists()):
            m = trimesh.load(src, force="mesh")
            up = info[t]["up"]
            lat = [i for i in range(3) if i != up]
            v = np.asarray(m.vertices, float) * info["scales"][t] * scale
            c = np.array(info[t]["center"]) * scale
            P = np.zeros_like(v)
            P[:, 0], P[:, 1] = v[:, lat[0]] - c[0], v[:, lat[1]] - c[1]
            P[:, 2] = v[:, up] - v[:, up].min()
            if typ == "knight":                   # head along +x in the body frame (real asymmetric shape)
                top = P[P[:, 2] > 0.5 * P[:, 2].max()]
                phi = np.arctan2(top[:, 1].mean(), top[:, 0].mean())
                cs, sn = np.cos(-phi), np.sin(-phi)
                P[:, 0], P[:, 1] = cs * P[:, 0] - sn * P[:, 1], sn * P[:, 0] + cs * P[:, 1]
            m.vertices = P
            m.export(dst)
            if typ == "knight":                   # collision: convex hull of the vertices of every horizontal slab (5 mm x scale), 20 % overlap
                h = 0.005 * scale
                zmax = P[:, 2].max()
                n = int(np.ceil(zmax / h))
                for i in range(n):
                    sel = P[(P[:, 2] >= i * h - 0.2 * h) & (P[:, 2] <= (i + 1) * h + 0.2 * h)]
                    if len(sel) < 6:
                        continue
                    hull = trimesh.convex.convex_hull(sel)
                    hull.export(cache / f"{pset}_knight_s{scale:.3f}_hull{i}.obj")
        if typ == "knight":
            parts = sorted(cache.glob(f"{pset}_knight_s{scale:.3f}_hull*.obj"), key=lambda f: int(f.stem.split("hull")[1]))
            if parts:
                out[typ]["parts"] = parts
        out[typ]["visual"] = dst
    return out


def radius_at(typ: str, z: float, scale: float = 1.0, pset: str = "kripner") -> float:
    pts = profile_points(typ, scale, pset)
    return float(np.interp(z, [p[0] for p in pts], [p[1] for p in pts]))
