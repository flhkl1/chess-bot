#!/usr/bin/env python3
"""Does a flat link plate of length L and width W fit a printer bed when rotated on it? (bounding rectangle; no brim/skirt, so keep >= 5 mm spare)
  python src/robot/analysis/bed_fit.py [--stl a.stl b.stl]   Bambu X1C 256 x 256 mm, Prusa MK3S+ 250 x 210 mm."""
import argparse
import numpy as np

BEDS = {"Bambu X1C 256x256": (256.0, 256.0), "Prusa MK3S+ 250x210": (250.0, 210.0)}


def fits(L, W, bx, by, step=0.25):
    th = np.deg2rad(np.arange(0, 90.01, step))
    return bool(np.any((L * np.cos(th) + W * np.sin(th) <= bx) & (L * np.sin(th) + W * np.cos(th) <= by)))


def max_len(W, bx, by):
    lo, hi = 100.0, 700.0
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if fits(mid, W, bx, by) else (lo, mid)
    return lo


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--stl", nargs="*", default=[]); a = ap.parse_args()
    plates = [("upper arm +140 (stock section)", 282.2, 67.3), ("forearm +150", 280.7, 64.5), ("upper arm +125", 267.1, 67.3), ("forearm +125", 255.7, 64.5), ("upper arm +150", 292.2, 67.3)]
    if a.stl:
        import trimesh
        plates = []
        for f in a.stl:
            e = sorted(trimesh.load(f).extents, reverse=True); plates.append((f.split("/")[-1], float(e[0]), float(e[1])))
    for nm, (bx, by) in BEDS.items():
        print(nm, "max plate length for W=64.5 / 67.3 mm:", round(max_len(64.5, bx, by), 1), "/", round(max_len(67.3, bx, by), 1))
        for n, L, W in plates:
            print(f"   {n}: {L:.1f} x {W:.1f} mm -> fits: {fits(L, W, bx, by)}, spare along the diagonal: {max_len(W, bx, by) - L:.1f} mm")
