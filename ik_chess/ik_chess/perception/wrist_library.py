"""Library of reachable, collision-free wrist-camera poses for the calibrated rig (offline; run through dibs: the Twin peaks at 1.1 GB).

  python -m ik_chess.perception.wrist_library --n 600000 --out ~/.cache/claude-scratch/percep-probe/lib.npz

Joint configurations are sampled uniformly inside the twin's own (narrowed) limits; FK is the twin's, the camera pose is composed
exactly as real/wrist_look.py does (twin scene frame -> real frame -> hand-eye mount), the lens is the UNDISTORTED newK of
camera_intrinsics_wrist.json. Per pose and square: pixels per square (0 unless all 4 corners are in the frame and in front), the
elevation of the viewing ray above the board plane and the range. Filters: floor/static/self collision from the planner's own
Clearance, and a WORST-CASE piece check (every square holds a king-height cylinder, measured calib heights + margin) against the
bounding spheres of every arm geom, because the pieces are what we do not know yet. The camera housing is in the model, in one of two variants (see housing_check.py)."""
from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np  # noqa: E402

from .rig import SQ, Rig  # noqa: E402

PIECE_R = 0.012            # m, king base radius (11.2 mm measured) + 1
PIECE_MARGIN = 0.008       # m above the tallest piece the arm must stay (a piece can lean / sit 2 mm off centre)
SELF_MIN = 0.003


def build_twin(rig: Rig, variant="measured"):
    """Twin with the camera hardware of `variant` ('measured' = the team's housing, contype 0, explicit distances; 'official' = the hex-nut geoms) and every housing geom asserted to be in the clearance set."""
    from .housing_check import build_variant
    tw = build_variant(rig, variant)
    assert len(tw.mo.cl.housing_g) > 0
    return tw


def cam_pose_real(tw, mount, q5):
    from real import handeye as H
    Tg = H.gripper_pose(tw.kin, q5)
    L = tw.L
    if L.scene_tilt:
        Rt = np.asarray(L.scene_tilt, float).reshape(3, 3)
        C = np.asarray(L.tilt_center, float)
        T = np.eye(4)
        T[:3, :3] = Rt.T @ Tg[:3, :3]
        T[:3, 3] = C + Rt.T @ (Tg[:3, 3] - C)
        Tg = T
    return Tg @ mount


def square_view(rig: Rig, T, K, size):
    """T: (4,4) T_robot<-cam in metres. -> px_sq (64,), elev_deg (64,), rng_mm (64,)."""
    Tc = np.linalg.inv(T)
    px, el, rg = np.zeros(64), np.zeros(64), np.zeros(64)
    cen = rig.centres / 1000.0
    for i in range(64):
        co = rig.square_corners(i) / 1000.0
        pc = co @ Tc[:3, :3].T + Tc[:3, 3]
        if (pc[:, 2] <= 0.02).any():
            continue
        uv = (pc @ K.T)
        uv = uv[:, :2] / uv[:, 2:3]
        if not ((uv[:, 0] > 0) & (uv[:, 0] < size[0]) & (uv[:, 1] > 0) & (uv[:, 1] < size[1])).all():
            continue
        px[i] = np.sqrt(0.5 * abs(np.dot(uv[:, 0], np.roll(uv[:, 1], -1)) - np.dot(uv[:, 1], np.roll(uv[:, 0], -1))))
        v = T[:3, 3] - cen[i]
        el[i] = np.degrees(np.arcsin(np.clip(v[2] / np.linalg.norm(v), -1, 1)))
        rg[i] = 1000 * np.linalg.norm(v)
    return px, el, rg


def worst_case_hits(tw, pd_kin, sq_scene, top_z):
    """True when any arm bounding sphere reaches a king-height cylinder over any square (scene frame, kinematics already in pd_kin)."""
    cl = tw.mo.cl
    c = pd_kin.geom_xpos[cl.arm_g]
    r = cl.pm.geom_rbound[cl.arm_g]
    d = np.linalg.norm(c[:, None, :2] - sq_scene[None, :, :2], axis=2)
    return bool(((d < r[:, None] + PIECE_R) & (c[:, None, 2] - r[:, None] < top_z)).any())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=600000)
    ap.add_argument("--out", default=str(Path.home() / ".cache/claude-scratch/percep-probe/lib.npz"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--variant", default="measured", choices=("measured", "official"))
    a = ap.parse_args()
    rig = Rig.load()
    tw = build_twin(rig, a.variant)
    rng = np.random.default_rng(a.seed)
    lo, hi = tw.jlo[:5], tw.jhi[:5]
    K, size = rig.wrist_K, rig.wrist_size
    cl = tw.mo.cl
    L = tw.L
    sq_scene = np.array([L.square_xyz(n) for n in SQ])
    top_z = L.board_top + max(rig.heights.values()) / 1000.0 + PIECE_MARGIN
    keep = dict(q=[], T=[], px=[], el=[], rg=[], clear=[])
    t0, ncam, ncol = time.time(), 0, 0
    ignore = tuple(tw.w.names)
    for k in range(a.n):
        q = lo + (hi - lo) * rng.random(5)
        T = cam_pose_real(tw, rig.mount, q)
        if T[2, 3] < 0.035 or T[2, 3] > 0.40:
            continue
        px, el, rg = square_view(rig, T, K, size)
        if (px >= 30).sum() < 1:
            continue
        ncam += 1
        q6 = np.r_[q, 0.0]
        clr = cl.min_dist(q6, ignore=ignore)
        if clr < 0.004 or cl.self_dist(q6) < SELF_MIN:
            continue
        if worst_case_hits(tw, cl.pd, sq_scene, top_z):
            ncol += 1
            continue
        for kk, v in zip(keep, (q, T, px, el, rg, clr)):
            keep[kk].append(v)
        if k % 50000 == 0:
            print(f"{k}/{a.n} {time.time() - t0:.0f}s seeing>=1sq {ncam} kept {len(keep['q'])} (worst-case piece hits {ncol})", flush=True)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(a.out, **{k: np.array(v, np.float32) for k, v in keep.items()}, joint_lo=lo, joint_hi=hi)
    print(f"done {time.time() - t0:.0f}s: {a.n} sampled, {ncam} see a square, {ncol} killed by worst-case pieces, {len(keep['q'])} kept -> {a.out}")


if __name__ == "__main__":
    main()
