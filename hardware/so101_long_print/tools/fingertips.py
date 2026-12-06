"""Slim, tapered fingertips for the long SO-101 follower gripper (issue #32 / cb-32).

The stock fixed jaw (part of Wrist_Roll_Follower_SO101) and Moving_Jaw_SO101 are solid wedges that are 7-9 mm thick at the pad and
14-16 mm thick 45 mm up.  This script trims their OUTER faces (the pad faces, servo pockets and screw holes are untouched) to a thin
linear taper and narrows the jaw width, and writes the trimmed parts in the stock print orientation (closing axis up: the layers are parallel to the jaw axis, so the bending stress runs along the layers).

  python -I tools/fingertips.py            # writes stl/fingertips/*.stl and tools/fingertips_geometry.json

Deterministic: only numpy, trimesh, shapely and manifold3d, no randomness.  Units mm.  Frames: the mesh frames of the upstream STLs
(identical to the MuJoCo asset frames x1000), closing axis = mesh x for both jaws.
"""
import json, pathlib, sys
import numpy as np, trimesh
from shapely.geometry import Polygon

ROOT = pathlib.Path(__file__).resolve().parents[1]
UP = ROOT / "upstream/SO-ARM100/STL/SO101/Individual"
OUT = ROOT / "stl/fingertips"

# ---- design parameters (distances s measured from the jaw tip along the jaw, mm) --------------------------------------------
T_TIP = 3.0        # outer-face thickness at the tip, measured from the local pad (inner) face
K_T = 0.11         # taper: thickness grows 0.11 mm per mm (6.3 deg per side); stock grows 0.25-0.38 mm per mm
W_TIP = 3.5        # half-width (across the finger) at the tip
K_W = 0.12         # half-width growth per mm (stock about 0.2 near the tip, then 0.1)
S_CUT = 58.0       # the trim ends 58 mm from the tip (gripper z = -46), where the wrist-roll housing starts
S_MAX = 70.0       # stations used to sample the stock inner face


def t_of(s):
    return T_TIP + K_T * s


def w_of(s):
    return W_TIP + K_W * s


def section_extents(m, axis, v, u_axis, w_axis):
    o = [0, 0, 0]; n = [0, 0, 0]; o[axis] = v; n[axis] = 1
    s = m.section(plane_origin=o, plane_normal=n)
    pts = np.vstack(s.discrete)
    return pts[:, u_axis].min(), pts[:, u_axis].max(), pts[:, w_axis].min(), pts[:, w_axis].max()


def prism(poly_pts, axis, lo, hi):
    """extrude a 2D polygon given in the plane of the two axes other than `axis` (in increasing axis order) along `axis` from lo to hi"""
    p = trimesh.creation.extrude_polygon(Polygon(poly_pts), hi - lo)      # along +z, xy polygon
    p.apply_translation([0, 0, lo])
    if axis == 2: return p
    if axis == 1:                  # polygon (x, z) -> need y extrusion: map (x,y,z)_prism -> (x, z_prism, y_prism)
        T = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    else:                          # axis 0: polygon (y, z)
        T = np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    p.apply_transform(T)
    return p


def trim(m, long_axis, tip_sign, tip_at, inner_sign, wide_axis):
    """Trim the outer face and the width of jaw mesh m.
    long_axis: mesh axis along the jaw (2 for the follower, 1 for the moving jaw); tip_sign: +1 if the tip is at +long (follower), -1 else.
    inner_sign: +1 if the pad (inner) face is the +x side (fixed jaw), -1 if it is the -x side (moving jaw)."""
    ss = np.arange(0.0, S_CUT + 0.5, 1.0)
    prof = []
    for s in ss:
        v = tip_at - tip_sign * (s + 0.3)
        a, b, c, d = section_extents(m, long_axis, v, 0, wide_axis)
        prof.append((s, a, b, c, d))
    prof = np.array(prof)
    # pad face position per station; outer boundary = pad face -/+ t(s), never cutting the pad side
    u_in = prof[:, 2] if inner_sign > 0 else prof[:, 1]
    u_out = u_in - inner_sign * t_of(ss)
    big = 200.0
    # polygon in (x, long) plane: keep x on the inner side of u_out
    pts = [(u_out[0], tip_at + tip_sign * 5)]
    pts += [(u, tip_at - tip_sign * s) for u, s in zip(u_out, ss)]
    s_end = tip_at - tip_sign * S_CUT
    pts += [(-inner_sign * big, s_end), (-inner_sign * big, tip_at - tip_sign * (S_CUT + big)), (inner_sign * big, tip_at - tip_sign * (S_CUT + big)), (inner_sign * big, tip_at + tip_sign * 5)]
    pa = prism(pts, wide_axis, -big, big)         # polygon coords are the two axes other than wide_axis, in increasing order
    # width polygon in (wide, long) plane
    wp = [(-w_of(0.0), tip_at + tip_sign * 5)]
    wp = [(-w_of(s), tip_at - tip_sign * s) for s in ss] + [(-big, s_end), (-big, tip_at - tip_sign * (S_CUT + big)), (big, tip_at - tip_sign * (S_CUT + big)), (big, s_end)] + [(w_of(s), tip_at - tip_sign * s) for s in ss[::-1]]
    wp = [(-w_of(0), tip_at + tip_sign * 5)] + wp + [(w_of(0), tip_at + tip_sign * 5)]
    if long_axis < wide_axis:                       # polygon must be in (axis order): swap to (long, wide)
        wp = [(b, a) for a, b in wp]
    pb = prism(wp, 0, -big, big)
    assert pa.is_volume and pb.is_volume, (pa.is_volume, pb.is_volume, Polygon(pts).is_valid, Polygon(wp).is_valid)
    out = trimesh.boolean.intersection([m, pa, pb], engine="manifold")
    return out, dict(s=ss.tolist(), u_in=u_in.tolist(), u_out=u_out.tolist())


def stock_rotation(m, name):
    """the proper rotation (one of 24) plus drop-to-bed that maps the upstream individual STL onto the stock print orientation
    (stl/stock_oriented/<name>.stl, TheRobotStudio's layout): the slim parts are printed exactly as the stock ones"""
    import itertools
    from scipy.spatial import cKDTree
    ref = trimesh.load(ROOT / "stl/stock_oriented" / f"{name}.stl", force="mesh")
    tree = cKDTree(ref.vertices); best = None; ds = []
    for perm in itertools.permutations(range(3)):
        for sg in itertools.product([1, -1], repeat=3):
            Rm = np.zeros((3, 3))
            for i, (pi, si) in enumerate(zip(perm, sg)): Rm[i, pi] = si
            if np.linalg.det(Rm) < 0: continue
            T = np.eye(4); T[:3, :3] = Rm
            q = m.copy(); q.apply_transform(T); q.apply_translation(-q.bounds[0])
            d = tree.query(q.vertices[:: max(1, len(q.vertices) // 600)])[0].mean()
            ds.append(d)
            if best is None or d < best[0]: best = (d, T)
    ds.sort(); assert best[0] < 1.0 and ds[1] > 3 * ds[0], (name, ds[:3])
    return best[1]


def orient_print(m, stock_mesh, name):
    T = stock_rotation(stock_mesh, name)
    q = m.copy(); q.apply_transform(T)
    q0 = stock_mesh.copy(); q0.apply_transform(T)
    q.apply_translation(-q0.bounds[0])
    return q


def overhang(m, ang=45.0):
    n = m.face_normals; a = m.area_faces
    low = m.triangles[:, :, 2].min(axis=1) > m.bounds[0][2] + 0.3
    return float(a[(n[:, 2] < -np.cos(np.radians(ang))) & low].sum())


SLABS = [(0.0, 20.0), (20.0, 40.0), (40.0, 62.0)]      # convex collision slabs of the trimmed tip (distance from the tip, mm)


def sim_export(fol, mov, f_new, m_new, info):
    """Meshes for the MuJoCo gripper, in the mesh frames of the stock lp assets (metres): visual = the trimmed jaw, collision = convex
    hulls of three slabs (20, 20 and 22 mm) of the trimmed tip; removes the stock collision pieces (assets/collision/*_cN.stl) that lie entirely within 62 mm of the tip."""
    import re
    sim = OUT / "sim"; sim.mkdir(exist_ok=True)
    A = ROOT.parents[1] / "src/robot/arms/assets/collision"
    rm = {}
    for tag, new, old, la, ts, nm, lp in (("fixed", f_new, fol, 2, +1, "wrist_roll_follower_so101_v1", "Wrist_Roll_Follower_SO101"),
                                          ("moving", m_new, mov, 1, -1, "moving_jaw_so101_v1", "Moving_Jaw_SO101")):
        tip = old.bounds[1][la] if ts > 0 else old.bounds[0][la]
        v = new.copy(); v.apply_scale(1e-3); v.export(sim / f"{nm}_slim.stl")
        for k, (a, b) in enumerate(SLABS):
            lo, hi = sorted([tip - ts * a, tip - ts * b])
            box = trimesh.creation.box(extents=[400, 400, 400]); T = np.eye(4)
            c = np.zeros(3); c[la] = 0.5 * (lo + hi); box.apply_translation(c)
            box.vertices[:, la] = np.where(box.vertices[:, la] > c[la], hi, lo)
            h = trimesh.boolean.intersection([new, box], engine="manifold").convex_hull
            h.apply_scale(1e-3); h.export(sim / f"{nm}_slim_tip{k}_collision.stl")
        gone = []
        for f in sorted(A.glob(f"{nm}_c*.stl"), key=lambda q: int(re.findall(r"_c(\d+)", q.name)[0])):
            vv = trimesh.load(f).vertices * 1e3
            s = (tip - vv[:, la]) * ts
            if s.max() <= 62.0: gone.append(int(re.findall(r"_c(\d+)", f.name)[0]))
        rm[tag] = gone
    info["sim"] = dict(remove_collision_pieces=rm, slabs_mm=SLABS, units="m, stock lp mesh frames")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    fol = trimesh.load(UP / "Wrist_Roll_Follower_SO101.stl", force="mesh")
    mov = trimesh.load(UP / "Moving_Jaw_SO101.stl", force="mesh")
    info = {}
    # fixed jaw: tip at mesh z max, closing axis x, width = mesh y, pad face = +x side
    f_new, f_prof = trim(fol, 2, +1, fol.bounds[1][2], +1, 1)
    # moving jaw: tip at mesh y min, closing axis x, width = mesh z, pad face = -x side
    m_new, m_prof = trim(mov, 1, -1, mov.bounds[0][1], -1, 2)
    for name, old, new, prof, up in (("Wrist_Roll_Follower_SO101_slim", fol, f_new, f_prof, (1, +1)),
                                     ("Moving_Jaw_SO101_slim", mov, m_new, m_prof, (2, +1))):
        assert new.is_watertight and new.is_winding_consistent, name + " not watertight"
        new.export(ROOT / "tools" / f"_{name}_meshframe.stl") if False else None
        pr = orient_print(new, old, name.replace('_slim', ''))
        pr.export(OUT / f"{name}.stl")
        so = trimesh.load(ROOT / "stl/stock_oriented" / (name.replace('_slim', '') + ".stl"), force="mesh")
        info[name] = dict(stock_overhang_mm2=round(overhang(so)), vol_stock_mm3=round(old.volume, 1), vol_new_mm3=round(new.volume, 1), removed_mm3=round(old.volume - new.volume, 1),
                          print_extents_mm=[round(x, 1) for x in pr.extents], overhang_mm2=round(overhang(pr)), watertight=bool(pr.is_watertight),
                          print_orientation="stock (stl/stock_oriented), closing axis x up")
        print(name, info[name])
    sim_export(fol, mov, f_new, m_new, info)
    json.dump(dict(params=dict(T_TIP=T_TIP, K_T=K_T, W_TIP=W_TIP, K_W=K_W, S_CUT=S_CUT), parts=info), open(ROOT / "tools/fingertips_geometry.json", "w"), indent=1)
    return f_new, m_new


if __name__ == "__main__":
    main()
