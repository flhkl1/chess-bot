"""Lengthen a link STL by inserting a straight extrusion of its own cross-section at a chosen cut plane.

The upstream SO-101 links are STL only (no CAD), so a different link length has to be made from the mesh.
Method (exact, no remeshing of the rest of the part):
  1. cut plane  x = x0  (x is the link's long axis; the tool rotates other axes for you with --axis)
  2. every triangle crossing the plane is split on it (new vertices lie exactly on the plane)
  3. everything with x > x0 moves by +delta
  4. the two cut outlines are joined by a ruled strip, which is exactly the extrusion of the cross-section at x0
Everything on each side of the cut is a rigid translate of the original, so servo pockets, screw holes and horn
interfaces at both ends are preserved bit for bit. The result is checked to be watertight, consistently wound, with
volume = original + area(x0) * delta.

usage:  lengthen_link.py in.stl out.stl --delta 50 [--x0 X | auto] [--axis 0] [--list]
  --list prints the candidate cut positions (stable cross-section plateaus) and exits.
Needs trimesh numpy scipy shapely.
"""
import argparse, sys, numpy as np, trimesh

def section_signature(m, x, axis=0):
    n = np.zeros(3); n[axis] = 1; o = np.zeros(3); o[axis] = x
    s = m.section(plane_origin=o, plane_normal=n)
    if s is None: return 0.0, 0, None
    p, _ = s.to_2D()
    keep = [i for i in range(3) if i != axis]
    return float(p.area), len(p.polygons_full), np.round(np.vstack([s.vertices.min(0)[keep], s.vertices.max(0)[keep]]), 1)

def candidates(m, axis=0, margin=25.0, step=1.0, window=3.0, tol=0.03):
    """x positions where the cross-section is stable (same polygon count, area within tol, same outline bounds) for +-window."""
    lo, hi = m.bounds[0][axis] + margin, m.bounds[1][axis] - margin
    xs = np.arange(lo, hi, step); sig = {x: section_signature(m, x, axis) for x in xs}
    out = []
    for x in xs:
        a0, n0, b0 = sig[x]
        if a0 <= 0: continue
        ok = True
        for dx in np.arange(-window, window + 1e-9, step):
            xx = x + dx
            if xx < lo or xx > hi: ok = False; break
            a, n, b = sig.get(xx) or section_signature(m, xx, axis)
            if n != n0 or abs(a - a0) > tol * a0 or b is None or np.abs(b - b0).max() > 1.5: ok = False; break
        if ok: out.append((float(x), a0, n0))
    return out

def lengthen(m, x0, delta, axis=0):
    V = m.vertices.copy(); F = m.faces.copy()
    # keep the plane away from existing vertices
    while np.abs(V[:, axis] - x0).min() < 1e-3: x0 += 2e-3
    side = V[:, axis] > x0
    shift = np.zeros(3); shift[axis] = delta
    newV = [V]; cache = {}; nv = len(V)
    # vertex copies: original index for lo-side use; hi side vertices are shifted in the output
    V_out = V.copy(); V_out[side] += shift
    pos_lo, pos_hi = [], []
    def cut_point(a, b):
        nonlocal nv
        key = (min(a, b), max(a, b))
        if key not in cache:
            t = (x0 - V[a, axis]) / (V[b, axis] - V[a, axis]); p = V[a] + t * (V[b] - V[a]); p[axis] = x0
            pos_lo.append(p); pos_hi.append(p + shift); cache[key] = (nv, nv + 1); nv += 2   # (lo copy index, hi copy index)
        return cache[key]
    tris, strips = [], []
    # indices of new vertices are appended after the originals: lo copy = base + 2k, hi copy = base + 2k + 1
    base = len(V)
    for f in F:
        s = side[f]
        if s.all() or (~s).all(): tris.append(tuple(f)); continue
        # rotate so f0 is the lone vertex
        k = 0 if s[1] == s[2] else (1 if s[0] == s[2] else 2)
        a, b, c = f[k], f[(k + 1) % 3], f[(k + 2) % 3]
        pi, pj = cut_point(a, b), cut_point(c, a)          # p on (a,b), q on (c,a)
        lone_hi = bool(side[a])
        lone_c = 1 if lone_hi else 0; other_c = 0 if lone_hi else 1
        p_l, q_l = pi[lone_c], pj[lone_c]; p_o, q_o = pi[other_c], pj[other_c]
        tris.append((a, p_l, q_l)); tris.append((p_o, b, c)); tris.append((p_o, c, q_o))
        if not lone_hi: strips.append((pj[0], pi[0], pi[1], pj[1]))   # (lo_q, lo_p, hi_p, hi_q)
        else:           strips.append((pi[0], pj[0], pj[1], pi[1]))   # (lo_p, lo_q, hi_q, hi_p)
    for q in strips:
        tris.append((q[0], q[1], q[2])); tris.append((q[0], q[2], q[3]))
    # new vertices were numbered (lo, hi) pairs from index `base`: rebuild in that order
    pairs = np.empty((2 * len(pos_lo), 3)); pairs[0::2] = np.array(pos_lo); pairs[1::2] = np.array(pos_hi)
    allV = np.vstack([V_out, pairs]) if len(pos_lo) else V_out
    out = trimesh.Trimesh(allV, np.array(tris), process=False)
    return out, x0

def check(orig, out, x0, delta, axis=0):
    n = np.zeros(3); n[axis] = 1; o = np.zeros(3); o[axis] = x0
    a = section_signature(orig, x0, axis)[0]
    want = orig.volume + a * delta
    res = dict(watertight=bool(out.is_watertight), winding=bool(out.is_winding_consistent), volume=float(out.volume),
               expected_volume=float(want), volume_err_mm3=float(out.volume - want),
               length_before=float(np.ptp(orig.vertices[:, axis])), length_after=float(np.ptp(out.vertices[:, axis])))
    res["ok"] = res["watertight"] and res["winding"] and abs(res["volume_err_mm3"]) < max(1.0, 1e-4 * want) and abs(res["length_after"] - res["length_before"] - delta) < 1e-6
    return res

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("inp"); ap.add_argument("out", nargs="?"); ap.add_argument("--delta", type=float, default=50.0)
    ap.add_argument("--x0", default="auto"); ap.add_argument("--axis", type=int, default=0); ap.add_argument("--list", action="store_true")
    a = ap.parse_args(); m = trimesh.load(a.inp, force="mesh")
    if a.list:
        for x, ar, n in candidates(m, a.axis): print(f"x={x:7.1f}  area={ar:7.1f} mm2  polygons={n}")
        sys.exit(0)
    cand = candidates(m, a.axis)
    if a.x0 == "auto":
        if not cand: sys.exit("no stable cross-section plateau found; pass --x0 explicitly")
        open_ = [c for c in cand if c[2] >= 2] or cand      # prefer open (two-rail) sections over solid blocks: lighter, no servo bosses
        x0 = min(open_, key=lambda c: (c[1], abs(c[0] - m.bounds.mean(0)[a.axis])))[0]   # lightest stable open section
    else: x0 = float(a.x0)
    out, x0 = lengthen(m, x0, a.delta, a.axis); r = check(m, out, x0, a.delta, a.axis)
    print(f"cut at x0={x0:.2f}, delta={a.delta} mm:", r)
    if not r["ok"]: sys.exit("verification FAILED, not writing output")
    if a.out: out.export(a.out)
