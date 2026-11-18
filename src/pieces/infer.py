# ruff: noqa: E741, SIM115, B007, B905, F841
"""Inference helpers: board detection from BoardNet heatmaps, canvas rectification, per-square recognition."""

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from sides import assign_sides

from data import CANVAS, IN, OUTER, canonical_quad, canvas_perm, order_ccw_visual, warp_canvas  # noqa: F401

LATTICE = np.array([[i, j] for j in range(9) for i in range(9)], np.float64)


def letterbox(img, size=IN):
    h, w = img.shape[:2]
    s = size / max(h, w)
    ox, oy = (size - w * s) / 2, (size - h * s) / 2
    A = np.array([[s, 0, ox], [0, s, oy]])
    out = cv2.warpAffine(
        img, A, (size, size), flags=cv2.INTER_AREA if s < 1 else cv2.INTER_LINEAR, borderValue=(114, 114, 114)
    )
    return out, A


def to_input(img512):
    x = torch.from_numpy(np.ascontiguousarray(img512)).permute(2, 0, 1).float() / 255.0
    return (x - 0.5) / 0.25


def hm_peaks(hm, thr=0.2, k=100):
    """hm: (H,W) numpy probabilities. NMS + 3x3 weighted centroid. Returns (n,3) x,y (input px), score."""
    t = torch.from_numpy(hm)[None, None]
    mx = F.max_pool2d(t, 3, 1, 1)
    keep = (t == mx) & (t > thr)
    ys, xs = np.nonzero(keep[0, 0].numpy())
    sc = hm[ys, xs]
    o = np.argsort(-sc)[:k]
    out = []
    H, W = hm.shape
    for y, x, s in zip(ys[o], xs[o], sc[o], strict=True):
        y0, y1, x0, x1 = max(y - 1, 0), min(y + 2, H), max(x - 1, 0), min(x + 2, W)
        w = hm[y0:y1, x0:x1]
        gy, gx = np.mgrid[y0:y1, x0:x1]
        cx, cy = (w * gx).sum() / w.sum(), (w * gy).sum() / w.sum()
        out.append((cx * 4 + 1.5, cy * 4 + 1.5, s))
    return np.array(out).reshape(-1, 3)


def _nms_radius(p, r):
    keep = []
    for x, y, sc in p:
        if all((x - kx) ** 2 + (y - ky) ** 2 > r * r for kx, ky, _ in keep):
            keep.append((x, y, sc))
    return np.array(keep).reshape(-1, 3)


def _lattice_fit(quad, g):
    """Board->input homography from a corner quad, refined on matched grid peaks. Returns (H, n_matched, sq_px)."""
    H0 = cv2.getPerspectiveTransform(OUTER.astype(np.float32), quad.astype(np.float32))
    P = cv2.perspectiveTransform(LATTICE.reshape(-1, 1, 2), H0).reshape(-1, 2)
    sq = np.linalg.norm(quad[1] - quad[0]) / 8
    if not len(g):
        return H0, 0, sq
    d = np.linalg.norm(P[:, None] - g[None, :, :2], axis=2)
    j = d.argmin(1)
    good = d[np.arange(81), j] < 0.35 * max(sq, 1)
    nm = int(good.sum())
    H = H0
    if nm >= 12:
        Hr, _ = cv2.findHomography(LATTICE[good], g[j[good], :2], cv2.RANSAC, 0.12 * max(sq, 1))
        if Hr is not None:
            q2 = cv2.perspectiveTransform(OUTER.reshape(-1, 1, 2), Hr).reshape(-1, 2)
            if np.abs(q2 - quad).max() < 0.5 * sq:
                H = Hr
    return H, nm, sq


def fit_board(prob, A):
    """prob (2,128,128) heatmap probabilities; A the 2x3 letterbox affine (image px -> input px).
    Corner candidates = corner-heatmap peaks (min 8 cells apart). Every 4-subset of the best 6 is scored by how many of
    the 81 lattice points land on grid-intersection peaks; the best subset wins. Returns dict(ok, corners (4,2) image px
    cyclic (CCW visual) start arbitrary, score (mean corner peak), n_matched (lattice points explained, 0..81))."""
    from itertools import combinations

    c = _nms_radius(hm_peaks(prob[1], 0.15, 30), 8 * 4)[:6]
    if len(c) < 4:
        return {"ok": False, "corners": None, "score": 0.0, "n_matched": 0}
    g = hm_peaks(prob[0], 0.25, 200)
    best = None
    for comb in combinations(range(len(c)), 4):
        quad = order_ccw_visual(c[list(comb), :2])
        area = abs(cv2.contourArea(quad.astype(np.float32)))
        if area < 200 or not cv2.isContourConvex(quad.astype(np.float32)):
            continue
        H, nm, sq = _lattice_fit(quad, g)
        key = (nm, c[list(comb), 2].sum())
        if best is None or key > best[0]:
            best = (key, H)
    if best is None:
        return {"ok": False, "corners": None, "score": 0.0, "n_matched": 0}
    (nm, sc), H = best
    Ai = cv2.invertAffineTransform(A)
    q = cv2.perspectiveTransform(OUTER.reshape(-1, 1, 2), H).reshape(-1, 2)
    return {
        "ok": True,
        "corners": (Ai[:, :2] @ q.T).T + Ai[:, 2],
        "score": float(sc / 4),
        "n_matched": int(nm),
    }


@torch.no_grad()
def board_probs(net, imgs_in):
    with torch.autocast("cuda", dtype=torch.float16):
        out = net(imgs_in.cuda())
    return torch.sigmoid(out.float()).cpu().numpy()


@torch.no_grad()
def square_forward(net, canvases):
    with torch.autocast("cuda", dtype=torch.float16):
        out = net(canvases.cuda())
    return {k: v.float().cpu().numpy() for k, v in out.items()}


def decode_board(out, perm, rule="lum"):
    """out: dict of arrays for ONE board (canvas cell order). perm: canvas cell -> chess square index.
    Returns type[64], side[64], occ[64] in chess order (side -1 for empty)."""
    typ_c = out["type"].argmax(-1)
    occ_c = out["occ"] > 0
    rank_c = perm // 8
    side_c, cl_c = assign_sides(
        out["emb"], typ_c > 0, out["lum"], rank_c, "lum" if rule == "oracle" else rule
    )
    typ, side, occ, cl = (np.zeros(64, int), -np.ones(64, int), np.zeros(64, bool), -np.ones(64, int))
    typ[perm], side[perm], occ[perm], cl[perm] = typ_c, side_c, occ_c, cl_c
    return typ, side, occ, cl
