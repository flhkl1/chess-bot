"""Gripper-to-neighbour clearance budget, stock jaws vs the slim fingertips (cb-32).

Model (a first-order geometric budget, NOT the IK planner): the long-arm gripper (stock STS3215 gripper servo + stock or slim
fixed jaw + stock or slim moving jaw, meshes in the MuJoCo gripper frame) descends vertically or leaning 15 deg onto one piece of a
full back rank (or a pawn row) with the jaws OPEN to the widest part of the piece above the pads + 2 mm per side, down to the grasp
height of the IK planner (GRASP_H in ik_chess/motion.py: TCP at 0.57-0.83 of the piece height), then closes on the neck.  The
clearance is the minimum distance from the gripper surface (30k sampled points) to the revolved neighbour pieces (exact 2D distance in
the (rho, z) half plane) over the whole descent, taken over the jaw yaw (the planner may choose any of 24 headings here) and, for a
lean, the lean direction (+-file).  The grasped piece itself is not counted.
  python -I tools/fingertip_clearance.py [--out results.json] [--procs N]   (heavy: run through dibs)
"""
import json, pathlib, sys, argparse, itertools
import numpy as np, trimesh, shapely, shapely.geometry as sg
from scipy.interpolate import RegularGridInterpolator
from trimesh.transformations import quaternion_matrix, rotation_matrix as RM

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fingertips as F

ASSETS = HERE.parents[2] / "src/robot/arms/assets"
PROF = json.load(open(HERE / "fingertip_piece_profiles.json"))
GRASP_H = {"K": 36.0, "Q": 46.0, "R": 28.0, "B": 34.0, "N": 30.0, "P": 28.0}          # ik_chess/motion.py, mm in the planner's native (Kripner) units
KRIP_H = {"K": 63.0, "Q": 57.3, "R": 38.3, "B": 54.2, "N": 47.4, "P": 33.9}
TCP = np.array([-7.9, -0.218, -98.1])            # site gripperframe, mm, gripper frame (z up toward the wrist, tip at -104.3)
BACK = "RNBQKBNR"
SKIN = 0.0        # mm: thickness of a high-friction skin on both pad faces; the pad faces move toward the piece by SKIN, so for a given piece the jaw bodies sit SKIN farther out (issue: friction skin)


def M(q, p):
    m = quaternion_matrix(q); m[:3, 3] = p; return m


FOL_T = M([0, 1, 0, 0], [0, -0.218214, 0.949706])
BJ = M([0.707107, 0.707107, 0, 0], [20.2, 18.8, -23.4])
MOV_T = M([1, 0, 0, 0], [0, 0, 18.9])
STS_T = M([0.707107, -0.707107, 0, 0], [7.7, 0.1, -23.4])


def load_grippers():
    fol = trimesh.load(F.UP / "Wrist_Roll_Follower_SO101.stl", force="mesh")
    mov = trimesh.load(F.UP / "Moving_Jaw_SO101.stl", force="mesh")
    fn, _ = F.trim(fol, 2, +1, fol.bounds[1][2], +1, 1)
    mn, _ = F.trim(mov, 1, -1, mov.bounds[0][1], -1, 2)
    sts = trimesh.load(ASSETS / "sts3215_03a_v1_lp.stl", force="mesh"); sts.apply_scale(1000)
    out = {}
    for tag, (f, m) in dict(stock=(fol, mov), slim=(fn, mn)).items():
        f = f.copy(); f.apply_transform(FOL_T); f.apply_translation([-SKIN, 0, 0])      # fixed pad face (skin face) stays at x = -7.9: the body moves outward by the skin thickness
        s = sts.copy(); s.apply_transform(STS_T)
        out[tag] = dict(fix=f, mov=m, sts=s)
    return out


def mov_at(m, q):
    m = m.copy(); m.apply_transform(BJ @ RM(q, [0, 0, 1]) @ MOV_T); return m


def inner_x(m, z, band=2.0):
    v = m.vertices
    while band < 40:                  # a widely opened jaw tip lifts above the TCP height: widen the band, then it is the tip inner corner
        s = v[np.abs(v[:, 2] - z) < band]
        if len(s): return s[:, 0].min()
        band *= 1.5
    return v[v[:, 2] < v[:, 2].min() + 3][:, 0].min()


def close_q(mov, width, z=-98.1):
    lo, hi = -0.3, 1.0
    for _ in range(36):
        q = .5 * (lo + hi)
        if inner_x(mov_at(mov, q), z) - SKIN < -7.9 + width: lo = q      # skin face = body face - SKIN
        else: hi = q
    return q


# ---------------------------------------------------------------- pieces
RHO = np.arange(0, 100.01, 0.5); ZZ = np.arange(-30, 150.01, 0.5)
_SDF = {}


def piece(name, L):
    p = PROF[name]["pieces"][L]; r = np.array(p["r"]); dz = p["dz"]
    return p["h"], (np.arange(len(r)) + 0.5) * dz, r


def sdf(name, L):
    k = (name, L)
    if k not in _SDF:
        h, zc, r = piece(name, L)
        pts = [(0, 0), (float(r[0]), 0.0)] + [(float(a), float(b)) for a, b in zip(r, zc)] + [(0.0, h)]
        poly = sg.Polygon(pts).buffer(0)
        G = np.array(np.meshgrid(RHO, ZZ, indexing="ij")).reshape(2, -1).T
        d = shapely.distance(poly, shapely.points(G)).reshape(len(RHO), len(ZZ))
        _SDF[k] = RegularGridInterpolator((RHO, ZZ), d, bounds_error=False, fill_value=None)
    return _SDF[k]


def neighbours(kind, i, pitch):
    nb = []
    if kind == "back":
        nb += [(BACK[i + d], d * pitch, 0.0) for d in (-1, 1) if 0 <= i + d < 8]
        nb += [("P", d * pitch, pitch) for d in (-1, 0, 1) if 0 <= i + d < 8]
    else:
        nb += [("P", d * pitch, 0.0) for d in (-1, 1) if 0 <= i + d < 8]
        nb += [(BACK[i + d], d * pitch, -pitch) for d in (-1, 0, 1) if 0 <= i + d < 8]
    return nb


def sample(m, n, seed):
    p, _ = trimesh.sample.sample_surface(m, n, seed=seed); return np.asarray(p)


def scan(G, name, pitch, L, tilt=0.0, margin=2.0, planner=True, yaws=np.arange(0, 360, 15), npts=9000, dz_step=5.0):
    """-> dict(best, yaw_best, rank_axis, file_axis, worst, gh, w_open, rg)"""
    kind, i = ("pawn", 3) if L == "P" else ("back", dict(K=4, Q=3, B=2, N=1, R=0)[L])
    h, zc, r = piece(name, L)
    gh = GRASP_H[L] / KRIP_H[L] * h
    rg = float(np.interp(gh, zc, r)); rmax = float(r[zc >= gh - 6.2].max())
    if planner:      # as ik_chess/motion.py: opening = piece diameter at the grasp height + OPEN_EXTRA 9 mm; fixed pad stands off GRIP_MARGIN 2.8 mm
        w_open = max(2 * rg + 9.0, 2 * rmax + 1.0)
        poses_c = (-7.9 + 2.8 + rg, -7.9 + rg)
    else:
        w_open = 2 * rmax + 2 * margin
        poses_c = (-7.9 + w_open / 2, -7.9 + rg)
    qo, qg = close_q(G["mov"], w_open), close_q(G["mov"], 2 * rg)
    zs = np.arange(gh, h + 25, dz_step)
    poses = [(qo, poses_c[0], z) for z in zs] + [(qg, poses_c[1], gh)]
    nbs = neighbours(kind, i, pitch)
    psis = (90, 270) if tilt else (90,)
    res = np.full((len(psis), len(yaws), len(poses)), 1e9)
    cache = {}
    for k, (q, xc, z) in enumerate(poses):
        key = round(q, 3)
        if key not in cache:
            cache[key] = np.vstack([sample(G["fix"], npts, 1), sample(mov_at(G["mov"], q), npts // 2, 2), sample(G["sts"], npts // 4, 3)])
        P = cache[key].copy(); P[:, 0] -= xc; P[:, 1] -= TCP[1]; P[:, 2] -= TCP[2]
        for a, yw in enumerate(yaws):
            c, s = np.cos(np.radians(yw)), np.sin(np.radians(yw))
            Y = np.stack([c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1], P[:, 2]], 1)
            for j, ps in enumerate(psis):
                if tilt:
                    ar = np.radians(ps); d = np.array([np.cos(ar), np.sin(ar), 0.0]); u = np.cross([0, 0, 1.0], d); t = np.radians(tilt)
                    ct, st = np.cos(t), np.sin(t); K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
                    Rm = ct * np.eye(3) + st * K + (1 - ct) * np.outer(u, u); Q = Y @ Rm.T
                else:
                    Q = Y.copy()
                Q[:, 2] += z
                Q = Q[(Q[:, 2] > 0) & (Q[:, 2] < 160)]
                m = 1e9
                if len(Q) == 0:
                    res[j, a, k] = m; continue
                for (tt, dx, dy) in nbs:
                    rho = np.hypot(Q[:, 0] - dx, Q[:, 1] - dy)
                    m = min(m, float(sdf(name, tt)(np.stack([np.clip(rho, 0, 100), np.clip(Q[:, 2], -30, 150)], 1)).min()))
                res[j, a, k] = m
    mn = res.min(2).max(0)                # best lean direction per yaw -> (yaw,)
    yl = list(yaws)
    return dict(best=float(mn.max()), yaw_best=float(yaws[mn.argmax()]), rank_axis=float(max(mn[yl.index(0)], mn[yl.index(180)])),
                file_axis=float(max(mn[yl.index(90)], mn[yl.index(270)])), worst=float(mn.min()), gh=gh, w_open=w_open, rg=rg)


_G = None


def _job(a):
    global _G
    if _G is None: _G = load_grippers()
    tag, name, pitch, L, tilt = a
    r = scan(_G[tag], name, pitch, L, tilt)
    return dict(grip=tag, set=name, pitch=pitch, piece=L, tilt=tilt, **r)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=str(HERE / "fingertip_clearance.json")); ap.add_argument("--procs", type=int, default=4)
    ap.add_argument("--quick", action="store_true"); ap.add_argument("--skin", type=float, default=0.0); ap.add_argument("--grips", default="stock,slim"); ap.add_argument("--tilts", default="0,15"); ap.add_argument("--pitches", default="35,45,50,57"); a = ap.parse_args()
    global SKIN; SKIN = a.skin
    sets = ["bauhaus_2in", "club_3in", "fide_c02", "uscf_regulation", "wood_war_admiral_44"]
    pitches = [int(x) for x in a.pitches.split(',')]
    jobs = list(itertools.product(a.grips.split(","), sets, pitches, "KQRBNP", [float(x) for x in a.tilts.split(",")]))
    if a.quick: jobs = jobs[:4]
    import multiprocessing as mp
    with mp.Pool(a.procs) as pool:
        out = []
        for i, r in enumerate(pool.imap_unordered(_job, jobs, chunksize=1)):
            out.append(r)
            if i % 20 == 0: print(i, len(jobs), flush=True)
    out.sort(key=lambda r: (r["set"], r["pitch"], r["piece"], r["tilt"], r["grip"]))
    json.dump(out, open(a.out, "w"), indent=0)


if __name__ == "__main__":
    main()
