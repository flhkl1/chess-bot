# ruff: noqa: SIM115
"""Sub-pixel refinement of board corners from a rough quad (used for ChessQ and Fenit; the rough quad comes from the detector or by hand).

Procedure: from the rough quad get the homography board(0..8) -> image; for each of the 49 inner X-corners (where 4 squares meet) run
cv2.cornerSubPix in a window of 0.3 square; keep points that moved <= 0.3 square; fit the homography to the kept points by RANSAC (threshold 0.06
square); outer corners = homography of (0,0),(8,0),(8,8),(0,8). Consistency check = number of RANSAC inliers (of 49) and the RMS inlier error in
squares; the result is accepted only with >= 25 inliers and RMS <= 0.06 square, otherwise the rough quad is kept and flagged."""

import cv2
import numpy as np

INNER = np.array([[i, j] for j in range(1, 8) for i in range(1, 8)], np.float64)
OUTER = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float64)


def h_from(quad):
    return cv2.getPerspectiveTransform(OUTER.astype(np.float32), np.asarray(quad, np.float32))


def quad_ok(q, shape):
    """Sanity of a board quad: convex, in/near the image, opposite sides within a factor 3, area >= 3% of the image."""
    q = np.asarray(q, np.float64)
    if not cv2.isContourConvex(q.astype(np.float32)):
        return False
    h, w = shape[:2]
    if (q < -0.2 * max(h, w)).any() or (q[:, 0] > 1.2 * w).any() or (q[:, 1] > 1.2 * h).any():
        return False
    d = np.linalg.norm(q - np.roll(q, -1, axis=0), axis=1)
    if max(d[0] / d[2], d[2] / d[0], d[1] / d[3], d[3] / d[1]) > 3:
        return False
    for k in range(4):  # interior angles 35..145 deg (rejects skinny slivers)
        a, b, c = q[k - 1], q[k], q[(k + 1) % 4]
        u, v = a - b, c - b
        ang = np.degrees(np.arccos(np.clip(u @ v / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-9), -1, 1)))
        if not 35 <= ang <= 145:
            return False
    return cv2.contourArea(q.astype(np.float32)) >= 0.06 * h * w


def refine(img_bgr, quad, iters=2):
    g = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    g = cv2.GaussianBlur(g, (0, 0), 1.0)
    quad = np.asarray(quad, np.float64)
    info = {"inliers": 0, "rms_sq": None, "accepted": False}
    if not quad_ok(quad, img_bgr.shape):
        info["rough_rejected"] = True
        return quad, info
    for _ in range(iters):
        H = h_from(quad)
        P = cv2.perspectiveTransform(INNER.reshape(-1, 1, 2), H).reshape(-1, 2)
        sq = np.linalg.norm(cv2.perspectiveTransform(np.array([[[4.0, 4.0]], [[5.0, 4.0]]]), H).reshape(2, 2)[0] - cv2.perspectiveTransform(np.array([[[4.0, 4.0]], [[5.0, 4.0]]]), H).reshape(2, 2)[1])
        win = max(int(0.3 * sq), 4)
        Q = P.astype(np.float32).reshape(-1, 1, 2).copy()
        cv2.cornerSubPix(g, Q, (win, win), (-1, -1), (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
        Q = Q.reshape(-1, 2)
        ok = np.linalg.norm(Q - P, axis=1) <= 0.3 * sq
        if ok.sum() < 12:
            return quad, info
        Hr, inl = cv2.findHomography(INNER[ok], Q[ok], cv2.RANSAC, 0.06 * sq)
        if Hr is None:
            return quad, info
        inl = inl.ravel().astype(bool)
        proj = cv2.perspectiveTransform(INNER[ok][inl].reshape(-1, 1, 2), Hr).reshape(-1, 2)
        rms = float(np.sqrt(np.mean(np.sum((proj - Q[ok][inl]) ** 2, 1))) / sq)
        newq = cv2.perspectiveTransform(OUTER.reshape(-1, 1, 2), Hr).reshape(-1, 2)
        info = {"inliers": int(inl.sum()), "rms_sq": rms, "accepted": bool(inl.sum() >= 25 and rms <= 0.06 and quad_ok(newq, img_bgr.shape)), "shift_sq": float(np.abs(newq - quad).max() / sq)}
        if not info["accepted"]:
            return quad, info
        quad = newq
    return quad, info


def inset_quad(outer, f):
    """Shrink a quad toward its centre by fraction f of each half-diagonal vector (used for hand-read OUTER board outlines: carved frames f~0.08,
    plain mats f~0.03)."""
    q = np.asarray(outer, np.float64)
    c = q.mean(0)
    return c + (q - c) * (1 - 2 * f)


def refine_robust(img_bgr, quad, trials=250, jitter=0.7, seed=0):
    """refine() from the rough quad AND from random perturbations of its corners (+-jitter of the mean square size); keeps the result with
    most inliers. Needed when the hand-read quad is off by up to ~half a square."""
    rng = np.random.default_rng(seed)
    quad = np.asarray(quad, np.float64)
    sq = np.sqrt(cv2.contourArea(quad.astype(np.float32))) / 8
    best_q, best = quad, {"inliers": -1, "accepted": False, "key": -9}
    for t in range(trials):
        q0 = quad if t == 0 else quad + rng.uniform(-jitter, jitter, quad.shape) * sq
        if not quad_ok(q0, img_bgr.shape):
            continue
        q, info = refine(img_bgr, q0)
        if not info.get("accepted"):
            continue
        sc = checker_score(img_bgr, q)
        info = {**info, "checker": sc}
        key = sc + 0.01 * info["inliers"]  # the alternation test decides; inliers break ties
        if key > best.get("key", -9) and sc >= 0.3:
            best_q, best = q, {**info, "key": key}
    best["accepted"] = best.get("key", -9) > -9
    return best_q, best


def checker_score(img_bgr, quad):
    """Resolves the lattice ambiguity (a sub-lattice or a shifted lattice has many inlier X-corners too). Warps the board to a canonical frame with a
    one-cell ring around it and measures the signed light/dark alternation: the 4 outermost rows/columns INSIDE the lattice must alternate like the
    interior (ratio ~1), the ring OUTSIDE must not (ratio ~0). Score = min(edge ratios) - max(ring ratios); ~0.6+ for a correct lattice."""
    g = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    S = 24
    dst = np.array([[S, S], [9 * S, S], [9 * S, 9 * S], [S, 9 * S]], np.float32)  # canonical: board (0..8) at 1..9, cells -1..8 -> 0..9
    M = cv2.getPerspectiveTransform(np.asarray(quad, np.float32), dst)
    w = cv2.warpPerspective(g, M, (10 * S, 10 * S), flags=cv2.INTER_AREA)
    valid = cv2.warpPerspective(np.ones_like(g), M, (10 * S, 10 * S), flags=cv2.INTER_NEAREST) > 0.5
    cell = np.full((10, 10), np.nan)
    for r in range(10):
        for c in range(10):
            sl = (slice(r * S + S // 4, r * S + 3 * S // 4), slice(c * S + S // 4, c * S + 3 * S // 4))
            if valid[sl].all():
                cell[r, c] = np.median(w[sl])  # median resists a piece standing on part of the cell
    par = (np.add.outer(np.arange(10), np.arange(10)) % 2).astype(float) * 2 - 1  # +-1 checker parity
    inner = cell[1:9, 1:9]
    d_in = np.nanmean(inner[par[1:9, 1:9] > 0]) - np.nanmean(inner[par[1:9, 1:9] < 0])
    if not np.isfinite(d_in) or abs(d_in) < 8:
        return -1.0

    def ratio(vals, pars):
        m = np.isfinite(vals)
        if m.sum() < 4 or (pars[m] > 0).sum() < 2 or (pars[m] < 0).sum() < 2:
            return None
        return (np.mean(vals[m][pars[m] > 0]) - np.mean(vals[m][pars[m] < 0])) / d_in

    edges = [ratio(cell[1, 1:9], par[1, 1:9]), ratio(cell[8, 1:9], par[8, 1:9]), ratio(cell[1:9, 1], par[1:9, 1]), ratio(cell[1:9, 8], par[1:9, 8])]
    ring = [ratio(cell[0, 1:9], par[0, 1:9]), ratio(cell[9, 1:9], par[9, 1:9]), ratio(cell[1:9, 0], par[1:9, 0]), ratio(cell[1:9, 9], par[1:9, 9])]
    edges = [e for e in edges if e is not None]
    ring = [abs(r) for r in ring if r is not None]
    if len(edges) < 3:
        return -1.0
    return float(min(edges) - (max(ring) if ring else 0.0))
