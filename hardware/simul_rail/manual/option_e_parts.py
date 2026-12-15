"""Printed parts of option E (the table is the rail): cap (rides on the angles, carries the plank) and keel (stem through the gap + foot under the plywood skin). mm; y across the gap, z up from the plywood top, x along the travel.
ESTIMATES / UNTESTED. python3 option_e_parts.py <outdir> -> STLs + parts_check_e.json"""
import sys, json, math, pathlib
import numpy as np, trimesh
BEDS = {"X1C": (256, 256), "MK3S+": (250, 210)}
PLY = 18.3; ANG_T = 3.18; STRAP_T = 3.18; GAP_U = 50.0; GAP_L = 84.0          # plywood skin, angle and strap thickness, gap in the skin, gap in the deck under it
YL = 29.0 + 0.0                                                                  # y of the hold-down bearings (strap spans 25 to 37.7)
YT = 31.0                                                                        # y of the load bearings (angle top leg spans 21.8 to 40.85)
def box(sx, sy, sz, cx, cy, cz):
    b = trimesh.creation.box([sx, sy, sz]); b.apply_translation([cx, cy, cz]); return b
def cylY(r, y0, y1, x, z):
    c = trimesh.creation.cylinder(radius=r, height=abs(y1-y0), sections=32); c.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [1, 0, 0])); c.apply_translation([x, (y0+y1)/2, z]); return c
def cylZ(r, z0, z1, x, y):
    c = trimesh.creation.cylinder(radius=r, height=abs(z1-z0), sections=32); c.apply_translation([x, y, (z0+z1)/2]); return c
def sub(m, cuts):
    for c in cuts: m = m.difference(c, engine="manifold")
    return m
def cap():
    """72 x 82 x 27.3 block, bottom 4.5 mm over the angles' top face (z = 3.18), top (plank face) at z = 31.8. Two load bearings (608, axle along y) at y = +-31 rest on the angles' top legs; each in a vertical slot (travel 2.4) pressed down by 2 M3 screws;
    two vertical M8 guide bearings hang from it (x = +24, y = +10.8 and x = -24, y = -10.8) (slotted holes along y, to preload them against the angles' vertical legs); 2 M5 into the keel at x = +-6; 4 M5 plank holes."""
    z0, z1 = 4.5, 31.8; m = box(72, 82, z1-z0, 0, 0, (z0+z1)/2); cuts = []
    zc = ANG_T+11.0                                                              # load bearing centre height 14.18
    for s in (-1, 1):
        cuts.append(box(24, 8.6, (zc+11+2.4+1)-(z0-1), 0, s*YT, ((zc+11+2.4+1)+(z0-1))/2))                  # window for the bearing (slot travel up to +2.4)
        cuts.append(box(8.4, 40, 10.8, 0, s*YT, zc+1.2))                                                       # axle slot, 10.8 tall: travel 2.4
        for dy in (-8, 8): cuts.append(cylZ(1.4, zc+5, z1+1, 0, s*YT+dy))                                      # M3 preload screws from the top
    for sx, sy in ((-1, -1), (1, 1)):                                                                           # diagonal pair: a guide bearing on each angle, at opposite x so the two do not touch
        if True:
            sl = box(8.4, 7.0, z1-z0+2, sx*24, sy*10.8, (z0+z1)/2); cuts.append(sl)                           # M8 guide axle: slotted along y (7 mm)
            cuts.append(cylZ(7.5, z1-4, z1+1, sx*24, sy*10.8))                                                 # head recess from the top
    for sx in (-1, 1): cuts.append(cylZ(2.75, z0-1, z1+1, sx*6, 0))                                          # M5 down into the keel inserts
    for sx in (-1, 1):
        for sy in (-1, 1): cuts.append(cylZ(2.75, z0-1, z1+1, sx*28, sy*37.0))                              # plank holes (M5)
    return sub(m, cuts)
def keel():
    """Stem 24 x 14 (through the 50 mm gap, between the angles) from z = 4.5 down to the foot; foot 40 x 81 x 31 under the plywood skin (84 mm gap in the deck) with two hold-down bearing windows at y = +-29
    (608, axle along y, top touching the strap's underside at z = -21.5); M8 x 25 axles: head outboard, nut inboard, in pockets."""
    zt = -(PLY+STRAP_T)                                                           # strap underside -21.48
    fz1 = zt-3.5; fz0 = fz1-31.0                                                  # foot top -24.98, bottom -57.98
    m = box(24, 14, 4.5-fz1+0.01, 0, 0, (4.5+fz1)/2).union(box(40, 81, fz1-fz0, 0, 0, (fz0+fz1)/2), engine="manifold"); cuts = []
    zb = zt-11.0                                                                   # hold-down bearing centre -32.48
    for s in (-1, 1):
        cuts.append(box(24, 8.6, (fz1+1)-(zb-12), 0, s*YL, ((fz1+1)+(zb-12))/2))
        cuts.append(cylY(4.2, 16.0, 41.0, 0, zb).apply_translation([0, 0, 0]) if False else cylY(4.2, 15.5, 41.0, 0, zb)); 
    cuts = [c for c in cuts]
    mm = m
    # axle holes are along y at +-29: build per side (mirror y)
    out = m
    for s in (-1, 1):
        out = out.difference(box(24, 8.6, (fz1+1)-(zb-12), 0, s*YL, ((fz1+1)+(zb-12))/2), engine="manifold")
        ax = cylY(4.2, 15.5, 41.0, 0, zb); ax.apply_translation([0, 0, 0])
        if s < 0: ax.apply_translation([0, -(15.5+41.0), 0])
        out = out.difference(ax, engine="manifold")
        hd = cylY(7.4, 36.2, 41.5, 0, zb);  nu = cylY(7.5, 15.5, 22.5, 0, zb)
        if s < 0: hd.apply_translation([0, -(36.2+41.5), 0]); nu.apply_translation([0, -(15.5+22.5), 0])
        out = out.difference(hd, engine="manifold").difference(nu, engine="manifold")
    for sx in (-1, 1):
        h = cylZ(3.4, 4.5-9.0, 4.5+0.5, sx*6, 0); out = out.difference(h, engine="manifold")              # M5 heat-set insert holes in the stem top
    return out
def fit():
    zt = -(PLY+STRAP_T)
    return dict(foot_half_width=40.5, deck_gap_half=GAP_L/2, foot_clear_each_side=round(GAP_L/2-40.5, 1), stem_half_width=7.0, between_angle_legs_half=GAP_U/2-ANG_T, stem_clear_each_side=round(GAP_U/2-ANG_T-7.0, 1),
                guide_bearing_inner_edge_y=round(GAP_U/2-ANG_T-22.0, 1), head_outboard_y_max=41.5, strap_bottom_z=round(zt, 2), foot_top_z=round(zt-3.5, 2), foot_bottom_z=round(zt-3.5-31, 2),
                deck_underside_z=-(PLY+38.0), foot_bottom_above_deck_underside=round((PLY+38.0)-(abs(zt-3.5-31)), 1), load_bearing_top_z=round(ANG_T+22, 2), cap_top_z=31.8, platform_top_z=62.0)
if __name__ == "__main__":
    out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); rec = {}
    for name, fn in (("e_cap", cap), ("e_keel", keel)):
        m = fn(); m.export(out/f"{name}.stl"); ext_ = (m.bounds[1]-m.bounds[0]).tolist()
        rec[name] = dict(extent_mm=[round(e, 1) for e in ext_], watertight=bool(m.is_watertight), volume_cm3=round(float(m.volume)/1000, 2), fits={b: bool(sorted(ext_)[1] <= max(d) and sorted(ext_)[0] <= max(d) and sorted(ext_)[2] <= 300) for b, d in BEDS.items()})
    rec["fit"] = fit(); json.dump(rec, open(out/"parts_check_e.json", "w"), indent=1); print(json.dumps(rec, indent=1))
