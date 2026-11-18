"""SO-101 arm geometry (Kripner's URDF + low-poly meshes) at named poses, its depth image from a camera, and lens clearance.

Poses: READY (start/end of every move), AWAY, HOME (folded rest), taken from third_party/vla-chess model.py ticks.
"""
import sys
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh

from geom import BOARD_TOP, K, cell_xy

VLA = Path("/home/andrew/berkeley/cs180/final_project/chess-bot/third_party/vla-chess")
sys.path.insert(1, str(VLA))
import model as M  # noqa: E402
from arm import mapping as A  # noqa: E402
from arm import so101_kin as SK  # noqa: E402

URDF = VLA / "assets/so101/so101.urdf"
BASE = SK.BASE.copy()   # metres


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _T(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = _rpy(*rpy)
    T[:3, 3] = xyz
    return T


def _v(s):
    return [float(x) for x in s.split()]


@lru_cache(None)
def _urdf():
    root = ET.parse(URDF).getroot()
    links = {}
    for l in root.findall("link"):
        vis = []
        for v in l.findall("visual"):
            o = v.find("origin")
            fn = v.find("geometry/mesh").get("filename")
            vis.append((_T(_v(o.get("xyz")), _v(o.get("rpy"))), fn))
        links[l.get("name")] = vis
    joints = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        joints[j.get("name")] = dict(parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                                     T=_T(_v(o.get("xyz")), _v(o.get("rpy"))), type=j.get("type"))
    return links, joints


@lru_cache(None)
def _mesh(fn):
    p = URDF.parent / fn
    p = p.with_name(p.stem.replace("_col", "") + ".stl") if p.suffix == ".obj" else p
    return trimesh.load(p, force="mesh")


POSES = {"READY": M.READY_TICKS, "AWAY": M.AWAY_TICKS, "HOME": M.HOME_TICKS}
ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
CHAIN = [("base_link", "shoulder_link", "shoulder_pan"), ("shoulder_link", "upper_arm_link", "shoulder_lift"),
         ("upper_arm_link", "lower_arm_link", "elbow_flex"), ("lower_arm_link", "wrist_link", "wrist_flex"),
         ("wrist_link", "gripper_link", "wrist_roll")]


def _rz(a):
    T = np.eye(4)
    T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    return T


def link_transforms(q5, jaw):
    links, joints = _urdf()
    T = {"base_link": BASE.copy()}
    for (par, ch, jn), q in zip(CHAIN, q5):
        T[ch] = T[par] @ joints[jn]["T"] @ _rz(q)
    T["moving_jaw_so101_v1_link"] = T["gripper_link"] @ joints["gripper"]["T"] @ _rz(jaw)
    return T


def arm_mesh(q5, jaw, lowpoly=True):
    """World-space (mm) vertices and faces of the whole arm."""
    links, _ = _urdf()
    T = link_transforms(q5, jaw)
    Vs, Fs, n = [], [], 0
    for name, Tl in T.items():
        for To, fn in links.get(name, []):
            m = _mesh(fn)
            V = np.asarray(m.vertices)
            W = (np.c_[V, np.ones(len(V))] @ (Tl @ To).T)[:, :3] * 1000.0
            Vs.append(W)
            Fs.append(np.asarray(m.faces) + n)
            n += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def pose_q(name):
    q = A.wire_to_qpos(A.wire_from_ticks(POSES[name]))
    return q[:5], q[5]


def depth_image(V, F, cam, step=4, w=1280, h=720):
    """Brute-force z-buffer depth (mm along the optical axis) of a triangle mesh at 1/step resolution; inf = empty."""
    ww, hh = w // step, h // step
    Ks = K.copy()
    Ks[:2] *= 1.0 / step
    p2, z = cam.proj(V, Ks)
    depth = np.full((hh, ww), np.inf)
    for tri in F:
        q, zz = p2[tri], z[tri]
        if (zz <= 1).any():
            continue
        x0, x1 = int(max(np.floor(q[:, 0].min() - 0.5), 0)), int(min(np.ceil(q[:, 0].max() - 0.5), ww - 1))
        y0, y1 = int(max(np.floor(q[:, 1].min() - 0.5), 0)), int(min(np.ceil(q[:, 1].max() - 0.5), hh - 1))
        if x1 < x0 or y1 < y0:
            continue
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        d = (q[1, 1] - q[2, 1]) * (q[0, 0] - q[2, 0]) + (q[2, 0] - q[1, 0]) * (q[0, 1] - q[2, 1])
        if abs(d) < 1e-9:
            continue
        l0 = ((q[1, 1] - q[2, 1]) * (gx - q[2, 0]) + (q[2, 0] - q[1, 0]) * (gy - q[2, 1])) / d
        l1 = ((q[2, 1] - q[0, 1]) * (gx - q[2, 0]) + (q[0, 0] - q[2, 0]) * (gy - q[2, 1])) / d
        l2 = 1 - l0 - l1
        ins = (l0 >= 0) & (l1 >= 0) & (l2 >= 0)
        if not ins.any():
            continue
        zi = 1.0 / (l0 / zz[0] + l1 / zz[1] + l2 / zz[2])
        sub = depth[y0:y1 + 1, x0:x1 + 1]
        upd = ins & (zi < sub)
        sub[upd] = zi[upd]
    return depth


def squares_hidden(depth, cam, step=4, heights=(5, 15, 25, 35, 45)):
    """8x8 [rank, file] share of a vertical piece-like column (heights mm above the board) behind the arm."""
    Ks = K.copy()
    Ks[:2] *= 1.0 / step
    out = np.zeros((8, 8))
    hh, ww = depth.shape
    for r in range(8):
        for f in range(8):
            x, y = cell_xy(f, r)
            P = np.array([[x, y, BOARD_TOP + hz] for hz in heights])
            p, z = cam.proj(P, Ks)
            ix, iy = np.clip(p[:, 0].astype(int), 0, ww - 1), np.clip(p[:, 1].astype(int), 0, hh - 1)
            out[r, f] = np.mean(depth[iy, ix] < z - 3.0)
    return out


@lru_cache(None)
def _link_pts(n=150, seed=0):
    links, _ = _urdf()
    rng = np.random.default_rng(seed)
    out = {}
    for name, vis in links.items():
        pts = []
        for To, fn in vis:
            V = np.asarray(_mesh(fn).vertices)
            V = V[rng.choice(len(V), min(n, len(V)), replace=False)]
            pts.append((np.c_[V, np.ones(len(V))] @ To.T)[:, :3])
        if pts:
            out[name] = np.vstack(pts)
    return out


def swept_points(n_sample=60000, seed=0, reach_xy=((-150, 150), (60, 420)), zmax=160):
    """World points (mm) covering the arm in every sampled pose whose gripper tip is over the board region, pointing down,
    plus READY / AWAY / HOME. A conservative stand-in for 'where the arm goes while playing' (no IK)."""
    rng = np.random.default_rng(seed)
    lo, hi = SK.Q_LO, SK.Q_HI
    pts = []
    poses = [pose_q(n) for n in POSES]
    qs = [p[0] for p in poses]
    for _ in range(n_sample):
        q = rng.uniform(lo, hi)
        T = SK.fk(q)
        tcp, appr, _ = SK.tcp(q)
        x, y, z = tcp * 1000
        if reach_xy[0][0] < x < reach_xy[0][1] and reach_xy[1][0] < y < reach_xy[1][1] and 0 < z < zmax and appr[2] < -0.7:
            qs.append(q)
    lp = _link_pts()
    for q in qs:
        T = link_transforms(q, 0.5)
        for name, P in lp.items():
            if name in T:
                pts.append((np.c_[P, np.ones(len(P))] @ T[name].T)[:, :3] * 1000.0)
    return np.vstack(pts), len(qs)
