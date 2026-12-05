#!/usr/bin/env python3
"""Build the extended SO-101 (upper arm and forearm +50 mm each, rabhishek100/so101-6dof-and-extended-versions)
from the vendored stock model in assets/so101.

python assets/so101_ext/build_ext.py --stl <path>/stl_files/so101_extended/SO101_extended_links_mod.stl
"""
import argparse
import re
import shutil
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

EXT = 0.050
HERE = Path(__file__).resolve().parent
STOCK = HERE.parent / "so101"
MOTOR_MASS = 0.055

LINKS = {
    "upper_arm": dict(stock="upper_arm_so101_v1", new="upper_arm_so101_ext50",
                      geom_pos=(-0.065085, 0.012, 0.0182), geom_quat=(0, 1, 0, 0), distal_x=-0.11257,
                      motor_pos=(-0.11257, -0.0155, 0.0187), body_mass=0.103),
    "lower_arm": dict(stock="under_arm_so101_v1", new="under_arm_so101_ext50",
                      geom_pos=(-0.0648499, -0.032, 0.0182), geom_quat=(0, 1, 0, 0), distal_x=-0.1349,
                      motor_pos=(-0.1224, 0.0052, 0.0187), body_mass=0.104),
}

SHIFTS = [
    ("-0.11257 -0.028 1.73763e-16", -0.11257),
    ("-0.11257 -0.0155 0.0187", -0.11257),
    ("-0.1349 0.0052 3.62355e-17", -0.1349),
    ("-0.1224 0.0052 0.0187", -0.1224),
    ("-0.0648499 -0.032 0.018\"", -0.0648499),
]


def geom_T(pos, quat_wxyz):
    w, x, y, z = quat_wxyz
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    T[:3, 3] = pos
    return T


def tf(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def stretched_target(pts, distal_x):
    mid = distal_x / 2
    out = pts.copy()
    out[out[:, 0] < mid, 0] -= EXT
    return out


def register(src, dst):
    rng = np.random.default_rng(0)
    a = src[rng.choice(len(src), min(6000, len(src)), replace=False)]
    b = dst[rng.choice(len(dst), min(12000, len(dst)), replace=False)]
    ca, cb = a.mean(0), b.mean(0)
    _, _, va = np.linalg.svd(a - ca, full_matrices=False)
    _, _, vb = np.linalg.svd(b - cb, full_matrices=False)
    best = None
    for sx in (1, -1):
        for sy in (1, -1):
            S = np.diag([sx, sy, sx * sy])
            R = vb.T @ S @ va
            if np.linalg.det(R) < 0:
                continue
            T0 = np.eye(4)
            T0[:3, :3] = R
            T0[:3, 3] = cb - R @ ca
            M, _, cost = trimesh.registration.icp(a, b, initial=T0, threshold=1e-9, max_iterations=200, scale=False)
            if best is None or cost < best[1]:
                best = (M, cost)
    return best[0]


def refine_proximal(e_body, s_body):
    best = None
    for cut in (0.035, 0.040, 0.045):
        sp = s_body[s_body[:, 0] > s_body[:, 0].max() - cut]
        ep = e_body[e_body[:, 0] > e_body[:, 0].max() - cut - 0.01]
        M, _, _ = trimesh.registration.icp(ep, sp, threshold=1e-9, max_iterations=200, scale=False)
        ang = np.degrees(np.arccos(np.clip((np.trace(M[:3, :3]) - 1) / 2, -1, 1)))
        p95 = np.percentile(cKDTree(tf(M, e_body)).query(sp)[0], 95)
        if ang < 2 and (best is None or p95 < best[1]):
            best = (M, p95)
    return tf(best[0], e_body), best[1]


def distal_shift(e_body, s_body, distal_x):
    sd = s_body[s_body[:, 0] < distal_x + 0.02]
    tree = cKDTree(e_body)
    best = None
    for dx in np.arange(-0.060, -0.040, 0.0005):
        d = tree.query(sd + [dx, 0, 0])[0]
        if best is None or np.median(d) < best[1]:
            best = (dx, np.median(d), np.percentile(d, 95))
    return best


def mesh_mass_props(m, mass):
    m = m.copy()
    m.density = mass / m.volume
    return m.center_mass, m.moment_inertia


def shifted_inertia(I, mass, c, p):
    d = np.asarray(c) - np.asarray(p)
    return I + mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))


def new_inertial(body_mass, com, I_com, stock_mesh, new_mesh, motor_old, motor_new):
    plastic_old = body_mass - MOTOR_MASS
    plastic_new = plastic_old * new_mesh.volume / stock_mesh.volume
    c_so, I_so = mesh_mass_props(stock_mesh, plastic_old)
    c_sn, I_sn = mesh_mass_props(new_mesh, plastic_new)
    rest_mass = body_mass - plastic_old - MOTOR_MASS
    rest_c = (body_mass * np.asarray(com) - plastic_old * c_so - MOTOR_MASS * np.asarray(motor_old))
    I_rest_origin = (shifted_inertia(I_com, body_mass, com, np.zeros(3))
                     - shifted_inertia(I_so, plastic_old, c_so, np.zeros(3))
                     - shifted_inertia(np.zeros((3, 3)), MOTOR_MASS, motor_old, np.zeros(3)))
    mass = rest_mass + plastic_new + MOTOR_MASS
    c = (rest_c + plastic_new * c_sn + MOTOR_MASS * np.asarray(motor_new)) / mass
    I_origin = (I_rest_origin + shifted_inertia(I_sn, plastic_new, c_sn, np.zeros(3))
                + shifted_inertia(np.zeros((3, 3)), MOTOR_MASS, motor_new, np.zeros(3)))
    I = I_origin - mass * (np.dot(c, c) * np.eye(3) - np.outer(c, c))
    return mass, c, I


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stl", required=True)
    args = ap.parse_args()

    if (HERE / "assets").exists():
        shutil.rmtree(HERE / "assets")
    shutil.copytree(STOCK / "assets", HERE / "assets")

    parts = trimesh.load(args.stl, force="mesh").split(only_watertight=False)
    parts = sorted([p for p in parts if len(p.faces) > 1000], key=lambda p: -p.extents.max())
    ext_mesh = {"upper_arm": parts[0], "lower_arm": parts[1]}

    xml = (STOCK / "so101.xml").read_text()
    urdf = (STOCK / "so101.urdf").read_text()
    inertials = {}
    for name, L in LINKS.items():
        stock = trimesh.load(STOCK / "assets" / f"{L['stock']}.stl", force="mesh")
        G = geom_T(L["geom_pos"], L["geom_quat"])
        s_body = tf(G, stock.vertices)
        e = ext_mesh[name].copy()
        e.apply_scale(0.001)
        target = stretched_target(s_body, L["distal_x"])
        M = register(e.vertices, target)
        e_body = tf(M, e.vertices)
        e_body, prox_p95 = refine_proximal(e_body, s_body)
        shift, dist_med, dist_p95 = distal_shift(e_body, s_body, L["distal_x"])
        print(f"{name}: extents stock {np.round(np.sort(stock.extents)[::-1]*1000,1)} ext {np.round(np.sort(e.extents)[::-1]*1000,1)} mm")
        print(f"  elbow-end fit p95 {prox_p95*1000:.2f} mm; wrist end sits {shift*1000:.1f} mm from stock"
              f" (median {dist_med*1000:.2f}, p95 {dist_p95*1000:.2f} mm)")
        assert prox_p95 < 0.001 and abs(shift + EXT) < 0.001 and dist_p95 < 0.0015, "registration off"
        print(f"  ext x-span in body frame: {e_body[:,0].min()*1000:.1f} .. {e_body[:,0].max()*1000:.1f} mm"
              f" (stock {s_body[:,0].min()*1000:.1f} .. {s_body[:,0].max()*1000:.1f})")
        e.vertices = tf(np.linalg.inv(G), e_body)
        e.export(HERE / "assets" / f"{L['new']}.stl")
        e.export(HERE / "assets" / f"{L['new']}_lp.stl")

        body = "upper_arm" if name == "upper_arm" else "lower_arm"
        m = re.search(rf'<body name="{body}"[^>]*>.*?(<inertial pos="([^"]+)" mass="([^"]+)" fullinertia="([^"]+)")', xml, re.S)
        com = np.array(m.group(2).split(), float)
        ixx, iyy, izz, ixy, ixz, iyz = np.array(m.group(4).split(), float)
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        stock_body = stock.copy()
        stock_body.vertices = s_body
        new_body = e.copy()
        new_body.vertices = e_body
        mo = np.array(L["motor_pos"])
        mn = mo + [-EXT, 0, 0]
        print(f"  watertight stock {stock.is_watertight} ext {e.is_watertight}, volume {stock.volume*1e6:.1f} -> {e.volume*1e6:.1f} cm3")
        mass, c, In = new_inertial(float(m.group(3)), com, I, stock_body, new_body, mo, mn)
        print(f"  mass {float(m.group(3))*1000:.1f} -> {mass*1000:.1f} g, com x {com[0]*1000:.1f} -> {c[0]*1000:.1f} mm, inertia eig {np.round(np.linalg.eigvalsh(In)*1e6,2)} g*m2*1e3")
        fi = f"{In[0,0]:.6g} {In[1,1]:.6g} {In[2,2]:.6g} {In[0,1]:.6g} {In[0,2]:.6g} {In[1,2]:.6g}"
        com_n = " ".join(f"{v:.7g}" for v in c)
        xml = xml.replace(m.group(1), f'<inertial pos="{com_n}" mass="{mass:.6g}" fullinertia="{fi}"')
        inertials[name] = (mass, c, In, com_n)

    for s, x in SHIFTS:
        new = s.replace(repr(x) if repr(x) in s else str(x), f"{x - EXT:.7g}", 1)
        xml = xml.replace(s, new)
        urdf = urdf.replace(s, new)
    for L in LINKS.values():
        xml = xml.replace(L["stock"], L["new"])
        urdf = urdf.replace(L["stock"], L["new"])
    for name, (mass, c, In, com_n) in inertials.items():
        link = "upper_arm_link" if name == "upper_arm" else "lower_arm_link"
        pat = re.compile(rf'(<link name="{link}">\s*<inertial>\s*<origin xyz=")[^"]+(" rpy="0 0 0"/>\s*<mass value=")[^"]+("/>\s*<inertia )[^/]+(/>)')
        urdf = pat.sub(lambda mm: f'{mm.group(1)}{com_n}{mm.group(2)}{mass:.6g}{mm.group(3)}'
                       f'ixx="{In[0,0]:.6g}" ixy="{In[0,1]:.6g}" ixz="{In[0,2]:.6g}" iyy="{In[1,1]:.6g}" iyz="{In[1,2]:.6g}" izz="{In[2,2]:.6g}"{mm.group(4)}', urdf)
    xml = xml.replace('<mujoco model="so101_new_calib">', '<mujoco model="so101_ext50">')
    (HERE / "so101.xml").write_text(xml)
    (HERE / "so101.urdf").write_text(urdf)
    for s, x in SHIFTS:
        print(f"shift {x:+.5f} -> {x-EXT:+.5f}: xml {xml.count(f'{x-EXT:.7g}')}x, urdf {urdf.count(f'{x-EXT:.7g}')}x")


if __name__ == "__main__":
    main()
