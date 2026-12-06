"""Per-square view quality of the FIXED overhead camera and of candidate positions for the second (diagonal) camera.
Env: BOARD_CELL (mm), BOARD_NEAR (mm, pan axis to playing area), KING_MM, ARM=extended.
python complement.py --out OUT.npz [--elevs 35:60:5] [--azs 0,45,...] [--n-pos 150] [--procs 6]
Per camera it stores 8x8 grids [rank, file]: elev_loc (deg), inframe (0/1, rectified 74.9 deg 1280x720), pxsq, n (pieces),
visok (share of pieces >=50% visible with head >=50% visible), vis (mean visible fraction), arm_ready, arm_home (arm hides the square's
piece column), plus lens position and clearances."""
import argparse
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).parent))
import armgeom
from fit import CENTRE, place_rect
from geom import BOARD_CY, BOARD_TOP, CELL, F, H, K, KING_MM, W, Cam, KRIPNER, board_corners_px, cell_xy, pose_from_corners
from render import build_scene, occlusion

POS = None
MESH = {}
TREE = None
SWEPT = None


def grids(cam, king, positions):
    n = np.zeros((8, 8)); vis = np.zeros((8, 8)); ok = np.zeros((8, 8))
    for pos in positions:
        items = build_scene([tuple(p) for p in pos["pieces"]], king)
        for it, o in zip(items, occlusion(items, cam, K)):
            r, f = it["r"], it["f"]
            n[r, f] += 1; vis[r, f] += o["vis"]; ok[r, f] += (o["vis"] >= 0.5) and (o["head"] >= 0.5)
    with np.errstate(invalid="ignore"):
        vis, ok = vis / n, ok / n
    elev = np.zeros((8, 8)); infr = np.zeros((8, 8)); px = np.zeros((8, 8))
    for r in range(8):
        for f in range(8):
            x, y = cell_xy(f, r)
            c = cam.C
            elev[r, f] = np.degrees(np.arctan2(c[2] - (BOARD_TOP + king / 2), np.hypot(c[0] - x, c[1] - y)))
            col = np.array([[x + dx, y + dy, BOARD_TOP + z] for dx in (-CELL / 2, CELL / 2) for dy in (-CELL / 2, CELL / 2) for z in (0, king)])
            p, z = cam.proj(col)
            infr[r, f] = float((z > 20).all() and (p[:, 0] > 0).all() and (p[:, 0] < W).all() and (p[:, 1] > 0).all() and (p[:, 1] < H).all())
            q, _ = cam.proj(np.array([[x - CELL / 2, y, BOARD_TOP], [x + CELL / 2, y, BOARD_TOP], [x, y - CELL / 2, BOARD_TOP], [x, y + CELL / 2, BOARD_TOP]]))
            px[r, f] = 0.5 * (np.linalg.norm(q[0] - q[1]) + np.linalg.norm(q[2] - q[3]))
    return dict(n=n, vis=vis, visok=ok, elev_loc=elev, inframe=infr, pxsq=px)


def arm_grids(cam):
    out = {}
    for nm in ("READY", "HOME"):
        D = armgeom.depth_image(*MESH[nm], cam)
        out[f"arm_{nm.lower()}"] = armgeom.squares_hidden(D, cam)
    return out


def clearance(cam):
    pole = np.c_[np.full(21, cam.C[0]), np.full(21, cam.C[1]), np.linspace(0, cam.C[2], 21)]
    return dict(lens_clear=float(TREE.query(cam.C)[0]), pole_clear=float(TREE.query(pole)[0].min()))


def task(a):
    kind, elev, az, king, n_pos, scale = a
    if kind == "overhead":
        import os
        oj = os.environ.get("OVERHEAD_JSON")      # output of overhead_pose.py: the overhead camera is placed by the algorithm instead of Kripner's fixed pose
        if oj:
            o = json.load(open(oj)); cam = Cam(o["eye_mm"], o["look_at_mm"])
        else:
            cam = Cam(KRIPNER["t"], KRIPNER["look_at"])
        dist = np.nan
    else:
        r = place_rect(elev, az, top_mm=king, scale=scale)
        if r is None:
            return None
        cam, dist, _ = r
    e, az_ = pose_from_corners(board_corners_px(cam), W, H, F)
    d = grids(cam, king, POS[:n_pos])
    d.update(arm_grids(cam))
    d.update({k: np.array(v) for k, v in clearance(cam).items()})
    d.update(lens=cam.C, aim=cam.C + cam.R[2] * 100, dist=np.array(dist), elev_pose=np.array(e), az_pose=np.array(az_),
             tilt=np.array(np.degrees(np.arcsin(-cam.R[2, 2]))), corners=board_corners_px(cam))
    return (f"{kind}_{elev:g}_{az:g}" + (f"_x{scale:g}" if scale != 1 else ""), d)


def rng_(s):
    a, b, c = (float(x) for x in s.split(":"))
    return list(np.arange(a, b + 1e-9, c))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--elevs", default="35:60:5")
    ap.add_argument("--azs", default="0,45,90,135,180,225,270,315")
    ap.add_argument("--scales", default="1")
    ap.add_argument("--n-pos", type=int, default=150)
    ap.add_argument("--procs", type=int, default=6)
    a = ap.parse_args()
    POS = json.load(open("results/pieces/camera/positions.json"))[::2]
    king = KING_MM
    for nm in ("READY", "HOME"):
        q, j = armgeom.pose_q(nm)
        MESH[nm] = armgeom.arm_mesh(q, j)
    import os
    if os.environ.get("IMAGING_Q"):                 # the arm is read in its imaging pose, not Kripner's READY
        iq = json.loads(os.environ["IMAGING_Q"]); MESH["READY"] = armgeom.arm_mesh(np.array(iq[:5], float), float(iq[5]))
    P, npose, nb = armgeom.swept_points(keep=0.3)
    TREE = cKDTree(P)
    print("arm volume", P.shape, npose, nb, flush=True)
    tasks = [("overhead", 0, 0, king, a.n_pos, 1.0)] + [("diag", e, float(az), king, a.n_pos, float(sc)) for e in rng_(a.elevs) for az in a.azs.split(",") for sc in a.scales.split(",")]
    res = {}
    with Pool(a.procs) as pool:
        for r in pool.imap_unordered(task, tasks):
            if r:
                for k, v in r[1].items():
                    res[f"{r[0]}/{k}"] = v
                print(r[0], flush=True)
    meta = dict(cell=CELL, board_cy=BOARD_CY, king=king, n_pos=a.n_pos, arm=str(armgeom.URDF))
    np.savez_compressed(a.out, meta=json.dumps(meta), **res)
