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

import os  # noqa: E402

ARM_URDFS = {"stock": VLA / "assets/so101/so101.urdf",
             # extended arm (+50 mm upper arm and forearm) from branch arm-choice / PR #34: git show origin/arm-choice:src/robot/arms/so101_extended.urdf
             "extended": Path(os.environ.get("ARM_EXT_URDF", Path(__file__).resolve().parents[2] / "robot/arms/so101_extended.urdf"))}
URDF = ARM_URDFS[os.environ.get("ARM", "stock")]
ARM_DIR = Path(__file__).resolve().parents[2] / "robot" / "arms"
PRESET_URDF = {"short": ARM_DIR / "so101_stock.urdf", "extended": ARM_DIR / "so101_extended.urdf", "long": ARM_DIR / "so101_ext125.urdf"}   # make_arm.PRESETS: (0,0), (50,50), (125,125)


def use_urdf(path):
    """Switch the arm model (a make_arm preset name or a URDF path); clears the cached meshes and transforms."""
    global URDF
    URDF = PRESET_URDF[path] if path in PRESET_URDF else Path(path)
    for f in (_urdf, _mesh, _link_pts):
        f.cache_clear()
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
def _link_pts(n=400, seed=0):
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


def tcp_world(q, jaw=0.5):
    """(tcp position mm, approach unit vector) of the URDF in use, from the same transforms as the meshes."""
    _, joints = _urdf()
    Tg = link_transforms(q, jaw)["gripper_link"]
    Tf = Tg @ joints["gripper_frame_joint"]["T"]
    return Tf[:3, 3] * 1000.0, -Tg[:3, 2]


def swept_points(n_sample=120000, seed=0, reach_xy=None, zmax=160, keep=1.0, margin=80.0, regions=(), poses=("READY", "AWAY", "HOME")):
    """World points (mm) covering the arm in every sampled pose whose gripper tip is over the board, pointing down,
    plus READY / AWAY / HOME. A conservative stand-in for 'where the arm goes while playing' (no IK).
    Returns (points, n_poses, n_board_poses)."""
    from geom import BOARD_CY, CELL
    if reach_xy is None:
        # the tip also leaves the board: captured-piece tray and clock sit about 60 mm outside the playing area (arm team's criteria)
        reach_xy = ((-4 * CELL - margin, 4 * CELL + margin), (BOARD_CY - 4 * CELL - margin, BOARD_CY + 4 * CELL + margin))
    rng = np.random.default_rng(seed)
    lo, hi = SK.Q_LO, SK.Q_HI
    pts = []
    qs = [pose_q(n)[0] for n in poses]
    nb = 0
    boxes = [reach_xy] + [((r[0], r[1]), (r[2], r[3])) for r in regions]   # (xmin, xmax, ymin, ymax) extra tip regions: clock, trays
    for _ in range(n_sample):
        q = rng.uniform(lo, hi)
        tcp, appr = tcp_world(q)
        x, y, z = tcp
        if 0 < z < zmax and appr[2] < -0.7 and any(b[0][0] < x < b[0][1] and b[1][0] < y < b[1][1] for b in boxes):
            qs.append(q)
            nb += 1
    lp = _link_pts()
    for q in qs:
        T = link_transforms(q, 0.5)
        for name, P in lp.items():
            if name in T:
                W = (np.c_[P, np.ones(len(P))] @ T[name].T)[:, :3] * 1000.0
                pts.append(W if keep >= 1 else W[rng.random(len(W)) < keep])
    return np.vstack(pts), len(qs), nb


def max_reach_over_table(n_sample=200000, seed=1):
    """Farthest y (mm) the tip reaches at z<60 mm pointing down, x within +-60 mm: the arm's usable reach."""
    rng = np.random.default_rng(seed)
    best = 0.0
    for _ in range(n_sample):
        q = rng.uniform(SK.Q_LO, SK.Q_HI)
        tcp, appr = tcp_world(q)
        if abs(tcp[0]) < 60 and 0 < tcp[2] < 60 and appr[2] < -0.7:
            best = max(best, tcp[1])
    return best
