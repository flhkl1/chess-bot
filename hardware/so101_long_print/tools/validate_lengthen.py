"""Validate tools/lengthen_link.py: regenerate rabhishek100's Extended links from the stock SO-ARM100 links and compare.
For each candidate cut position it prints surface-distance statistics (mm) between the regenerated and the upstream Extended mesh,
overall and split into the two end zones (which are rigid copies of the stock ends, so they should match to ~0) and the middle.
usage: validate_lengthen.py <repo kit dir>"""
import sys, pathlib, numpy as np, trimesh
from scipy.spatial import cKDTree
ROOT = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools")); import lengthen_link as L
STK = ROOT/"upstream/SO-ARM100/STL/SO101/Individual"
ext = sorted(trimesh.load(ROOT/"upstream/rabhishek100/stl_files/so101_extended/SO101_extended_links_mod.stl", force="mesh").split(only_watertight=False), key=lambda p: -p.extents.max())
def stats(a, b, n=60000):
    pa, _ = trimesh.sample.sample_surface(a, n); pb, _ = trimesh.sample.sample_surface(b, n)
    d1 = cKDTree(pb).query(pa)[0]; d2 = cKDTree(pa).query(pb)[0]
    return pa, d1, pb, d2
res = {}
for name, e in (("Upper_arm_SO101", ext[0]), ("Under_arm_SO101", ext[1])):
    st = trimesh.load(STK/f"{name}.stl", force="mesh"); delta = float(np.ptp(e.vertices[:, 0]) - np.ptp(st.vertices[:, 0]))
    cands = L.candidates(st, 0)
    print(f"\n{name}: stock length {np.ptp(st.vertices[:,0]):.2f}, upstream Extended {np.ptp(e.vertices[:,0]):.2f}, delta {delta:.2f}; stable cut candidates: {[round(c[0],1) for c in cands][::3]}")
    best = None
    for x0 in sorted(set(round(c[0], 0) for c in cands))[::4]:
        out, xc = L.lengthen(st, x0, delta, 0); r = L.check(st, out, xc, delta, 0)
        # the upstream file may be rotated 180 degrees about an axis relative to stock: try the 4 proper orientations, keep the best
        trial = []
        for ang, ax in ((0, [1, 0, 0]), (180, [1, 0, 0]), (180, [0, 1, 0]), (180, [0, 0, 1])):
            g = out.copy(); g.apply_transform(trimesh.transformations.rotation_matrix(np.radians(ang), ax, point=out.bounds.mean(0)))
            g.apply_translation(e.bounds[0] - g.bounds[0])      # align the bounding boxes (the upstream file sits at a different origin)
            trial.append((stats(g, e, 15000), g))
        (pa, d1, pb, d2), g = min(trial, key=lambda t: np.concatenate([t[0][1], t[0][3]]).mean())
        pa, d1, pb, d2 = stats(g, e)
        mid = (pa[:, 0] > e.bounds[0][0] + 35) & (pa[:, 0] < e.bounds[1][0] - 35)
        dd = np.concatenate([d1, d2]); score = float(np.percentile(dd, 95))
        print(f" x0={x0:6.1f} ok={r['ok']} vol={r['volume']/1000:.1f} cm3 (upstream {e.volume/1000:.1f}) mean={dd.mean():.2f} p95={score:.2f} max={dd.max():.2f} mm; "
              f"ends(regen->upstream) mean={d1[~mid].mean():.2f} p95={np.percentile(d1[~mid],95):.2f}")
        if best is None or score < best[0]: best = (score, x0)
    res[name] = best; print(f" best cut for {name}: x0={best[1]:.0f} (p95 {best[0]:.2f} mm)")
