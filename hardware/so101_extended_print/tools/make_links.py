"""Make follower/leader link STLs at a chosen length by lengthening upstream meshes (see LENGTHENING.md).

  make_links.py --upper-total 110 --under-total 110 --out stl/candidates/plus110
Totals are the extra length beyond the STOCK link, per link. Up to +50 mm the stock link is stretched; beyond that the
Extended link (rabhishek100) is stretched further, so the lighter two-rail middle of his design is kept.
Both arms use the same files (leader and follower share the links, see LEADER.md): print each file twice.
The output is laid flat for printing. Nothing here is a final size until the 57 mm study (#31) decides.
"""
import argparse, pathlib, sys, numpy as np, trimesh
ROOT = pathlib.Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT/"tools"))
import lengthen_link as L, orient
EXT_DELTA = {"upper": 50.02, "under": 50.24}   # measured: upstream Extended minus stock
def base_mesh(which, total, force_stock=False):
    if force_stock or total <= EXT_DELTA[which] + 1e-6:
        name = "Upper_arm_SO101" if which == "upper" else "Under_arm_SO101"
        return trimesh.load(ROOT/f"upstream/SO-ARM100/STL/SO101/Individual/{name}.stl", force="mesh"), total, "stock"
    parts = sorted(trimesh.load(ROOT/"upstream/rabhishek100/stl_files/so101_extended/SO101_extended_links_mod.stl", force="mesh").split(only_watertight=False), key=lambda p: -p.extents.max())
    return parts[0 if which == "upper" else 1], total - EXT_DELTA[which], "extended"
if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--upper-total", type=float, required=True); ap.add_argument("--under-total", type=float, required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--base", choices=["auto", "stock"], default="auto", help="stock: always stretch the stock link, cutting in its strongest stable open section (about 3x stiffer span than the Extended two-rail span, heavier)")
    a = ap.parse_args(); out = pathlib.Path(a.out); out.mkdir(parents=True, exist_ok=True)
    for which, total in (("upper", a.upper_total), ("under", a.under_total)):
        m, delta, base = base_mesh(which, total, a.base == "stock")
        if delta == 0: new, x0 = m, 0.0
        else:
            cand = L.candidates(m, 0); open_ = [c for c in cand if c[2] >= 2] or cand
            if not cand: sys.exit(f"{which}: no stable cut found")
            x0 = (max if a.base == "stock" else min)(open_, key=lambda c: (c[1], -abs(c[0] - m.bounds.mean(0)[0])) if a.base == "stock" else (c[1], abs(c[0] - m.bounds.mean(0)[0])))[0]
            new, x0 = L.lengthen(m, x0, delta, 0); r = L.check(m, new, x0, delta, 0)
            if not r["ok"]: sys.exit(f"{which}: verification failed {r}")
        flat = orient.best_flat(new); name = "Upper_arm" if which == "upper" else "Under_arm"
        f = out/f"{name}_SO101_plus{total:.0f}{'_stock' if a.base == 'stock' else ''}.stl"; flat.export(f)
        print(f"{f.name}: base={base}, cut x0={x0:.1f}, delta={delta:.1f}, length {np.ptp(new.vertices[:,0]):.1f} mm, flat footprint {flat.extents[0]:.0f} x {flat.extents[1]:.0f} x {flat.extents[2]:.0f} mm, watertight={flat.is_watertight}, vol {flat.volume/1000:.0f} cm3")
