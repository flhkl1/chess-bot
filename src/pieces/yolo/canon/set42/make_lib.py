"""Piece meshes of the rig's wooden set (15 inch folding magnetic set, king 76 mm: A&A / AMEROUS style) from ONE side-view product
picture, in the renderer's mesh-library format (index.json + one OBJ per piece, height 1, base centre at the origin, z up).

  python make_lib.py PROFILES.json OUT_DIR

PROFILES.json: per type (K Q B N R P) the left and right edge of the silhouette on every pixel row from the top to the foot
(`L`, `R`, in px from the piece's own left edge); the one used is profiles.json in this folder (see README.md).
Pawn, bishop and queen are lathed from the outline. The rook gets six merlons, the king a flat cross from its outline's top rows, the
knight a lathed foot under ellipses lofted through its outline (the right side view; no carving). Three sets: the outline as measured,
7 % slimmer and 6 % stouter, because the brands of this family differ by about that much.
"""
import json
import math
import os
import sys

import numpy as np

NSEG = 48
REAL_MM = {"K": 76.0}                  # the listing's king height: the scale of the picture


def smooth(r, s=1.2):
    k = np.exp(-0.5 * (np.arange(-4, 5) / s) ** 2)
    k /= k.sum()
    return np.convolve(np.pad(r, 4, mode="edge"), k, mode="valid")


def ring(cx, cy, a, b, z, n=NSEG):
    t = np.arange(n) * 2 * math.pi / n
    return np.c_[cx + a * np.cos(t), cy + b * np.sin(t), np.full(n, z)]


def loft(rings, cap0=True, cap1=True):
    """Rings of equal vertex count, bottom to top -> (V, F) with quads between neighbours and fans on the ends."""
    V = [p for r in rings for p in r]
    n = len(rings[0])
    F = []
    for i in range(len(rings) - 1):
        a, b = i * n, (i + 1) * n
        for j in range(n):
            k = (j + 1) % n
            F.append((a + j, a + k, b + k, b + j))
    if cap0:
        V.append(np.mean(rings[0], 0))
        c = len(V) - 1
        F += [(c, (j + 1) % n, j) for j in range(n)]
    if cap1:
        V.append(np.mean(rings[-1], 0))
        c = len(V) - 1
        a = (len(rings) - 1) * n
        F += [(c, a + j, a + (j + 1) % n) for j in range(n)]
    return np.array(V, float), F


def box(x0, x1, y0, y1, z0, z1):
    V = np.array([(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)], float)
    F = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    return V, F


def wedge(r0, r1, a0, a1, z0, z1, n=6):
    """A block between two radii and two angles (a merlon)."""
    t = np.linspace(a0, a1, n)
    V, F = [], []
    for z in (z0, z1):
        for r in (r0, r1):
            V += [(r * math.cos(a), r * math.sin(a), z) for a in t]
    q = lambda layer, rad, i: (layer * 2 + rad) * n + i  # noqa: E731
    for i in range(n - 1):
        F += [(q(0, 0, i), q(0, 0, i + 1), q(0, 1, i + 1), q(0, 1, i)), (q(1, 0, i), q(1, 1, i), q(1, 1, i + 1), q(1, 0, i + 1)),
              (q(0, 1, i), q(0, 1, i + 1), q(1, 1, i + 1), q(1, 1, i)), (q(0, 0, i), q(1, 0, i), q(1, 0, i + 1), q(0, 0, i + 1))]
    F += [(q(0, 0, 0), q(0, 1, 0), q(1, 1, 0), q(1, 0, 0)), (q(0, 0, n - 1), q(1, 0, n - 1), q(1, 1, n - 1), q(0, 1, n - 1))]
    return np.array(V, float), F


def merge(parts):
    V, F, o = [], [], 0
    for v, f in parts:
        V.append(v)
        F += [tuple(i + o for i in face) for face in f]
        o += len(v)
    return np.vstack(V), F


def outline(o):
    """px rows from the foot up: z (px above the foot), left and right edge."""
    L, R = np.array(o["L"], float)[::-1], np.array(o["R"], float)[::-1]
    ok = ~np.isnan(L)
    for a in (L, R):
        a[~ok] = np.interp(np.where(~ok)[0], np.where(ok)[0], a[ok])
        pad = np.pad(a, 3, mode="edge")                             # a 7-row median: single rows where a highlight broke the outline
        a[:] = np.median(np.stack([pad[i:i + len(a)] for i in range(7)]), 0)
    return np.arange(len(L), dtype=float), L, R + 1.0


def lathe_rows(z, r, lo=0, hi=None):
    hi = len(z) if hi is None else hi
    return [ring(0, 0, max(r[i], 0.3), max(r[i], 0.3), z[i]) for i in range(lo, hi)]


def build(t, o, fat=1.0):
    z, L, R = outline(o)
    n = len(z)
    foot = slice(2, max(8, int(0.12 * n)))
    axis = float(np.median((L[foot] + R[foot]) / 2))
    r = smooth((R - L) / 2) * fat
    if t in ("P", "B", "Q"):
        parts = [loft(lathe_rows(z, r))]
    elif t == "R":
        zc = int(round(n * 0.915))
        rt = float(np.median(r[zc:n - 1]))
        body = loft(lathe_rows(z, r, 0, zc + 1))
        parts = [body]
        for k in range(6):
            a0 = k * math.pi / 3
            parts.append(wedge(0.60 * rt, rt, a0, a0 + math.radians(40), z[zc] - 1.0, float(n)))
        parts.append(loft([ring(0, 0, 0.62 * rt, 0.62 * rt, z[zc] - 1.0), ring(0, 0, 0.62 * rt, 0.62 * rt, z[zc] + 0.2 * (n - zc))]))
    elif t == "K":
        top = int(0.76 * n)
        arm = top + int(np.argmax(r[top:]))                      # the cross's arms: the widest row of the top quarter above the crown
        # the crown's rim is wider than the cross: look for the arms above the last strong narrowing instead
        w = r[top:]
        necks = [i for i in range(2, len(w) - 2) if w[i] <= w[i - 2] and w[i] <= w[i + 2] and w[i] < 0.6 * w[:i].max()]
        zx = top + (necks[0] if necks else int(0.5 * len(w)))     # the junction of the crown's dome and the cross
        parts = [loft(lathe_rows(z, r, 0, zx + 1))]
        d = 0.42 * float(r[zx:].max()) * 2
        for i in range(zx, n):
            c = (L[i] + R[i]) / 2 - axis
            parts.append(box(c - r[i], c + r[i], -d / 2, d / 2, z[i], z[i] + 1.0))
        _ = arm
    elif t == "N":
        c = (L + R) / 2 - axis
        sym = np.abs(smooth(c)) < 0.035 * (R - L).max()
        zb = 0
        while zb < n - 1 and (sym[zb] or zb < 0.1 * n):
            zb += 1
        zb = max(int(0.12 * n), min(zb, int(0.34 * n)))
        base_r = float(np.max(r[: max(4, int(0.1 * n))]))
        thick = 0.34 * base_r * 2                                  # the horse's body: about a third of the foot's diameter each way
        rings = lathe_rows(z, r, 0, zb)
        for i in range(zb, n):
            u = (i - zb) / max(1, n - 1 - zb)
            b = min(r[i], thick * (1.0 - 0.45 * u))
            k = min(1.0, (i - zb) / 6.0)                           # blend the round foot into the body over a few rows
            rings.append(ring(c[i] * k, 0, max(r[i], 0.3), max(r[i] * (1 - k) + b * k, 0.3), z[i]))
        parts = [loft(rings)]
    V, F = merge(parts)
    V = V / float(n)
    V[:, 2] -= V[:, 2].min()
    V /= V[:, 2].max()
    rad = np.hypot(V[:, 0], V[:, 1])
    foot_r = float(rad[V[:, 2] < 0.12].max())
    return V, F, foot_r, float(rad.max())


def main():
    prof = json.load(open(sys.argv[1]))
    out = sys.argv[2]
    os.makedirs(out, exist_ok=True)
    hk = len(prof["K"]["L"])
    index, dims = [], {}
    for sid, fat in (("set42_a", 1.0), ("set42_b", 0.93), ("set42_c", 1.06)):
        for t in "KQBNRP":
            V, F, foot_r, max_r = build(t, prof[t], fat)
            name = f"{sid}_{t}.obj"
            with open(os.path.join(out, name), "w") as f:
                f.write("".join(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in V))
                f.write("".join("f " + " ".join(str(i + 1) for i in face) + "\n" for face in F))
            h_mm = len(prof[t]["L"]) / hk * REAL_MM["K"]
            dims[t] = round(h_mm, 1)
            index.append(dict(id=f"{sid}_{t}", set=sid, type=t, file=name, base_radius=foot_r, max_radius=max_r, n_faces=len(F),
                              source="outline of one product picture (A&A 15 inch magnetic wooden set), lathed", license="own geometry",
                              author="yuan", title=f"set42 {t}", tier="A", rel_h=1.0, asym=0.0, style="staunton", height_mm=round(h_mm, 1),
                              foot_mm=round(2 * foot_r * h_mm * fat / fat, 1)))
    json.dump(index, open(os.path.join(out, "index.json"), "w"), indent=1)
    json.dump(dict(height_mm=dims, rel={t: round(dims[t] / dims["K"], 4) for t in dims}), open(os.path.join(out, "dims.json"), "w"), indent=1)
    print(len(index), "meshes;", "heights mm", dims)
    for e in index[:6]:
        print(e["id"], "faces", e["n_faces"], "foot diameter mm", e["foot_mm"], "max radius", round(e["max_radius"], 3))


if __name__ == "__main__":
    main()
