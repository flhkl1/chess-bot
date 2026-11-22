"""What a camera will see of each square, BEFORE taking the image: in-frame, pixels per square, elevation, and the chance that
neighbouring pieces hide it. Neighbours are unknown, so occlusion is the EXPECTATION over boards sampled from per-square class
beliefs (default: any square holds any of the 13 classes with equal chance, i.e. illegal positions included; no game-state prior).

A square's sample points are a column over its centre at heights spanning pawn..king (measured, calib/piece_profiles.json);
a point is hidden when the ray to the camera passes through a neighbour's cylinder (measured base radius, per-type height).
vis[s] = expected fraction of the column that is visible."""
from __future__ import annotations

import numpy as np

from .rig import SQ, TYPES, Rig


def _blocked(P, cam, bxy, brad, bh, ignore):
    """P (S,3) points, cam (3,), blockers bxy (B,2), radii (B,), heights (B,) -> (S,B) bool: the point->camera segment passes through blocker b's cylinder."""
    d = cam[None, :] - P                                        # (S,3)
    dxy = d[:, :2]
    L2 = (dxy ** 2).sum(1) + 1e-12
    rel = bxy[None, :, :] - P[:, None, :2]                      # (S,B,2)
    tstar = np.clip((rel * dxy[:, None, :]).sum(2) / L2[:, None], 0, 1)
    perp2 = ((rel - tstar[..., None] * dxy[:, None, :]) ** 2).sum(2)
    inside = perp2 < brad[None, :] ** 2
    half = np.sqrt(np.maximum(brad[None, :] ** 2 - perp2, 0)) / np.sqrt(L2)[:, None]
    tin = np.clip(tstar - half, 0, 1)                           # entry parameter: the lowest z of the crossing (the camera is above)
    z = P[:, None, 2] + tin * d[:, None, 2]
    return inside & (z < bh[None, :]) & ~ignore


def sample_boards(rig: Rig, n, belief=None, rng=None):
    """n boards: (n,64) type index 0..5 or -1 (empty), from belief (64,13) (default uniform over the 13 classes)."""
    rng = rng or np.random.default_rng(0)
    b = np.full((64, 13), 1 / 13) if belief is None else np.asarray(belief, float)
    cum = np.cumsum(b, 1)
    c = (rng.random((n, 64, 1)) > cum[None]).sum(2).clip(0, 12)
    return np.where(c == 0, -1, (c - 1) % 6)


def view_stats(rig: Rig, name: str, belief=None, n_boards=48, cols=(2, 10, 22, 36, 50), seed=0):
    """-> dict of (64,) arrays for fixed camera `name`: in_frame, px_sq (sqrt of the square's pixel area), elev_deg, vis (expected visible fraction of the column), vis_low (pawn-height column only)."""
    fc = rig.cams[name]
    cam = fc.cam
    w, h = fc.size
    c = cam.center
    px_sq, in_frame, elev = np.zeros(64), np.zeros(64), np.zeros(64)
    for i in range(64):
        co = rig.square_corners(i)
        uv = cam.project(co)
        a = 0.5 * abs(np.dot(uv[:, 0], np.roll(uv[:, 1], -1)) - np.dot(uv[:, 1], np.roll(uv[:, 0], -1)))
        px_sq[i] = np.sqrt(a)
        in_frame[i] = float(np.all((uv[:, 0] > 0) & (uv[:, 0] < w) & (uv[:, 1] > 0) & (uv[:, 1] < h)))
        v = c - rig.centres[i]
        elev[i] = np.degrees(np.arcsin(v[2] / np.linalg.norm(v)))
    hts = np.array([rig.heights[t] for t in TYPES])
    rad = np.array([rig.radii[t] for t in TYPES])
    boards = sample_boards(rig, n_boards, belief, np.random.default_rng(seed))
    vis, vis_low = expected_vis_from(rig, c, np.arange(64), boards, cols)
    return dict(in_frame=in_frame, px_sq=px_sq, elev_deg=elev, vis=vis * in_frame, vis_low=vis_low * in_frame)


def expected_vis_from(rig: Rig, c, sqs, boards, cols=(2, 10, 22, 36, 50)):
    """Expected visible fraction of each square's column from a camera centre c (mm, robot frame), averaged over `boards` ((n,64) type or -1).
    -> (vis (len(sqs),) over all column heights, vis_low over the 3 lowest heights (a pawn-height piece))."""
    hts = np.array([rig.heights[t] for t in TYPES])
    rad = np.array([rig.radii[t] for t in TYPES])
    c = np.asarray(c, float)
    vis, vis_low = np.zeros(len(sqs)), np.zeros(len(sqs))
    for k, i in enumerate(sqs):
        P = np.array([rig.centres[i] + [0, 0, z] for z in cols], float)
        acc = np.zeros(len(cols))
        for bd in boards:
            idx = np.flatnonzero((bd >= 0) & (np.arange(64) != i))
            if len(idx) == 0:
                acc += 1
                continue
            bl = _blocked(P, c, rig.centres[idx, :2], rad[bd[idx]], hts[bd[idx]] + rig.centres[idx, 2], np.zeros((len(cols), len(idx)), bool))
            acc += ~bl.any(1)
        f = acc / len(boards)
        vis[k], vis_low[k] = f.mean(), f[:3].mean()
    return vis, vis_low
