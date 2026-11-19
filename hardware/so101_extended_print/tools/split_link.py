"""Split a long link into two printable pieces joined by a butt splice with a printed tenon/mortise key and double inset fish plates.

Why: the one-piece long links (282 / 281 mm) fit only a Bambu X1C, on the diagonal. Each piece of the split link (about 130-152 mm) fits a
Prusa MK3S+ (250 x 210 mm) straight with 10 mm of margin, and also a 180 x 180 mm bed.

Splice (per rail, the link has two parallel rails; all dimensions in mm, rail = 18 or 10 wide, 24 deep):
  * butt cut across the long axis at LC, in the constant-section span, away from the servo pockets and the spring ear
  * tenon (on the low half) / mortise (high half): 16 long, 12 or 4 wide, 8 high, with a 45-degree underside so it prints without support
  * fish plates 116 long x 5 thick, inset flush into a pocket on BOTH thickness faces of each rail (4 plates per link), carrying the bending
    as flange cover plates; plate gap 0.15
  * 4 x M3 x 20 socket cap screws per rail (8 per link) at +-20 and +-38 mm from the cut, hole 3.4, counterbore 6.2 x 3 in the top plate,
    a hex pocket (6.0 across flats x 4.2) in the rail core for an M3 nyloc nut, ring side toward the bottom plate
BEARING-type shear transfer (issue #67): 4 x 3 mm steel dowel pins per rail (8 per link) at +-30 and +-46 mm, between the bolts, through plate+core+plate, printed hole 2.85 mm reamed to 3.0 mm after assembly, so the shear is carried in bearing, not by friction.
Assembled = A + B + plates reproduces the one-piece link except bolt holes, the 0.15 mm gaps and the hex pockets (checked by --check).
usage: split_link.py in.stl out_prefix --lc 130.2   (lc in the part's own coordinates along its long axis)
Needs trimesh numpy scipy shapely manifold3d.
"""
import argparse, itertools, numpy as np, trimesh
from shapely.geometry import Polygon
PL, TP, G = 116.0, 5.0, 0.15          # plate length, plate thickness (= pocket depth), clearance
HOLE_D, CB_D, CB_H = 3.4, 6.2, 3.0
NUT_AF, NUT_H = 6.0, 4.2
BOLT_DX = (-38.0, -22.0, 22.0, 38.0)      # M3 clamp bolts (clearance holes)
DOWEL_DX = (-46.0, -30.0, 30.0, 46.0)     # 3 mm steel dowel pins, bearing-type shear transfer: printed hole 2.85, reamed to 3.0 through the assembled stack
DOWEL_HOLE_D = 2.85
TEN_L, TEN_H = 16.0, 8.0

def union(p): return trimesh.boolean.union(p, engine="manifold")
def diff(a, tools): return trimesh.boolean.difference([a] + tools, engine="manifold") if tools else a
def inter(a, b): return trimesh.boolean.intersection([a, b], engine="manifold")

class Frame:
    """maps (l = long axis, w = width axis, z = thickness/up) to the part's own x, y, z."""
    def __init__(self, mesh):
        self.a = int(np.argmax(mesh.extents)); self.w = [i for i in (0, 1) if i != self.a][0]
        self.lo, self.hi = mesh.bounds
    def P(self, l, w, z):
        v = np.zeros(3); v[self.a] = l; v[self.w] = w; v[2] = z; return v
    def box(self, l0, l1, w0, w1, z0, z1):
        p, q = self.P(l0, w0, z0), self.P(l1, w1, z1); return trimesh.creation.box(bounds=[np.minimum(p, q), np.maximum(p, q)])
    def cyl(self, l, w, z0, z1, r, sections=32):
        c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sections); c.apply_translation(self.P(l, w, (z0 + z1) / 2)); return c
    def prism_z(self, poly_lw, z0, z1):
        """polygon given in (l, w) coordinates extruded along z"""
        m = trimesh.creation.extrude_polygon(poly_lw, z1 - z0); v = np.array([self.P(x, y, z0 + zz) for x, y, zz in m.vertices])
        out = trimesh.Trimesh(v, m.faces, process=True)
        if out.volume < 0: out.invert()
        return out
    def prism_l(self, poly_wz, l0, l1):
        """polygon given in (w, z) coordinates extruded along the long axis"""
        m = trimesh.creation.extrude_polygon(poly_wz, l1 - l0); v = np.array([self.P(l0 + e, x, y) for x, y, e in m.vertices])
        out = trimesh.Trimesh(v, m.faces, process=True)
        if out.volume < 0: out.invert()
        return out

def hexagon(l, w, af):
    R = af / np.sqrt(3.0)                       # corners on the long axis, flats facing +-w
    return Polygon([(l + R * np.cos(np.radians(k)), w + R * np.sin(np.radians(k))) for k in range(0, 360, 60)])

def rails_at(mesh, F, lc):
    o = np.zeros(3); o[F.a] = lc; n = np.zeros(3); n[F.a] = 1
    s = mesh.section(plane_origin=o, plane_normal=n); out = []
    for e in s.discrete:
        out.append((e[:, F.w].min(), e[:, F.w].max(), e[:, 2].min(), e[:, 2].max()))
    return sorted(out)

def split(mesh, lc):
    F = Frame(mesh); rails = rails_at(mesh, F, lc); assert len(rails) == 2, f"expected two rails at the cut, got {rails}"
    pockets, holes, nutp, tenons, mortises, top_plates, bot_plates = [], [], [], [], [], [], []
    spec = []
    for (w0, w1, z0, z1) in rails:
        wc, rw, depth = (w0 + w1) / 2, w1 - w0, z1 - z0
        core0, core1 = z0 + TP, z1 - TP
        pockets += [F.box(lc - PL / 2, lc + PL / 2, w0 - 0.02, w1 + 0.02, z1 - TP, z1 + 1.0), F.box(lc - PL / 2, lc + PL / 2, w0 - 0.02, w1 + 0.02, z0 - 1.0, z0 + TP)]
        bolts = [lc + dx for dx in BOLT_DX]
        dowels = [lc + dx for dx in DOWEL_DX]
        for ld in dowels: holes.append(F.cyl(ld, wc, z0 - 2.0, z1 + 2.0, DOWEL_HOLE_D / 2))
        for lb in bolts:
            holes.append(F.cyl(lb, wc, z0 - 2.0, z1 + 2.0, HOLE_D / 2))
            nutp.append(F.prism_z(hexagon(lb, wc, NUT_AF + 0.1), core0 - 0.01, core0 + NUT_H))
        # key: tenon on the low half, mortise on the high half
        tw = min(12.0, rw - 6.0); th = min(TEN_H, (core1 - core0) - 4.0); zc = (core0 + core1) / 2
        sect = Polygon([(wc - tw / 2, zc + th / 2), (wc + tw / 2, zc + th / 2), (wc + tw / 2, zc - th / 2 + tw / 2), (wc, zc - th / 2), (wc - tw / 2, zc - th / 2 + tw / 2)])
        tenons.append(F.prism_l(sect, lc - 1.0, lc + TEN_L))      # starts 1 mm inside the low half so the union is solid
        mortises.append(F.prism_l(sect.buffer(0.15, join_style=2), lc, lc + TEN_L + 0.5))
        # plates
        # the plate is the removed material itself (rail outline included, so rounded edges match), shortened by the gap at both ends
        pt = inter(mesh, F.box(lc - PL / 2 + G, lc + PL / 2 - G, w0 - 0.5, w1 + 0.5, z1 - TP, z1 + 1.0))
        pb = inter(mesh, F.box(lc - PL / 2 + G, lc + PL / 2 - G, w0 - 0.5, w1 + 0.5, z0 - 1.0, z0 + TP))
        cbs = [F.cyl(lb, wc, z1 - CB_H, z1 + 1.0, CB_D / 2) for lb in bolts]; hs = [F.cyl(lb, wc, z0 - 2.0, z1 + 2.0, HOLE_D / 2) for lb in bolts] + [F.cyl(ld, wc, z0 - 2.0, z1 + 2.0, DOWEL_HOLE_D / 2) for ld in dowels]
        top_plates.append(diff(pt, hs + cbs)); bot_plates.append(diff(pb, hs))
        spec.append(dict(rail_w=float(rw), rail_depth=float(depth), tenon_w=float(tw), tenon_h=float(th), bolts_l=[float(b) for b in bolts], dowels_l=[float(d) for d in dowels], bolt_w=float(wc)))
    lowbox = F.box(F.lo[F.a] - 5, lc, F.lo[F.w] - 5, F.hi[F.w] + 5, -5, F.hi[2] + 5); highbox = F.box(lc, F.hi[F.a] + 5, F.lo[F.w] - 5, F.hi[F.w] + 5, -5, F.hi[2] + 5)
    A = union([diff(inter(mesh, lowbox), pockets + holes + nutp)] + tenons)
    B = diff(inter(mesh, highbox), pockets + holes + nutp + mortises)
    return A, B, top_plates, bot_plates, spec, F

def check(mesh, A, B, top_plates, bot_plates, n=40000):
    asm = union([A, B] + top_plates + bot_plates)
    pa, _ = trimesh.sample.sample_surface(mesh, n); d1 = trimesh.proximity.closest_point(asm, pa)[1]
    pb, _ = trimesh.sample.sample_surface(asm, n); d2 = trimesh.proximity.closest_point(mesh, pb)[1]
    # d1: every point of the one-piece surface to the assembled link (the outside shape); d2 would include the internal bolt holes and nut pockets, so it is not used
    return dict(volume_one_piece=float(mesh.volume), volume_assembled=float(asm.volume), max_dev_mm=float(d1.max()), p99_dev_mm=float(np.percentile(d1, 99)), p999_dev_mm=float(np.percentile(d1, 99.9)),
                mean_dev_mm=float(d1.mean()), frac_points_over_0p3mm=float((d1 > 0.3).mean()), watertight=[bool(A.is_watertight), bool(B.is_watertight)]), asm

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("inp"); ap.add_argument("out_prefix"); ap.add_argument("--lc", type=float, required=True); ap.add_argument("--check", action="store_true")
    a = ap.parse_args(); m = trimesh.load(a.inp, force="mesh")
    A, B, tp, bp, spec, F = split(m, a.lc)
    for nm, x in (("A", A), ("B", B)): x.export(f"{a.out_prefix}_{nm}.stl"); print(nm, "watertight", x.is_watertight, "extents", np.round(x.extents, 1).tolist(), "volume cm3", round(x.volume / 1000, 1))
    trimesh.util.concatenate(tp + bp).export(f"{a.out_prefix}_plates_assembled.stl")
    if a.check: print(check(m, A, B, tp, bp)[0])
