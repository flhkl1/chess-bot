"""Classical board finder built from basic operations, for boards with many corners hidden (pieces, fallen pieces, hands).

It does not look for a complete checker pattern. Steps:
  1. X-corner candidates: saddle points of the smoothed image (det of the Hessian < 0), kept only if a ring of samples around the
     point changes sign exactly 4 times at two radii (a piece edge gives 2, texture gives many). The Hessian also gives the two
     edge directions at each corner (the directions along which the second derivative is zero).
  2. Lattice steps: from each corner, along each of its 4 edge directions, the nearest corner inside a narrow cone whose own edge
     directions agree. The mutual links fall into two directions; their median vectors are the steps u and v. (A vote over all pairwise
     displacements can settle on a sheared, finer or coarser lattice when half the candidates are false. It did.)
  3. Lattice coordinates: grown from a seed, neighbour by neighbour, the local step following what is found (perspective).
  4. Homography from lattice coordinates to pixels (RANSAC); then every candidate on a predicted lattice node is taken and the fit repeated.
  5. Which 8x8 block of the lattice is the board: square interiors, straight sides, and X-corners only on lines 1..7 (see _window).
  6. Other regular patterns in view: lattices are peeled off one at a time, the most board-like one is kept (see find).

find(img) -> dict(ok, why (None or the reason it is not ok), corners (4,2) of the playing area in lattice order (not a1..a8: the board's
                  orientation is not decided here), H (board squares -> px, origin at the first corner), n_corners, n_clear, contrast,
                  window_margin (score lead over the next best 8x8 position), ms)
Sizes are for squares of roughly 15 to 110 px.
"""
import time

import cv2
import numpy as np

def _ring(g, pts, r, n=16):
    a = np.arange(n) * 2 * np.pi / n
    xs = (pts[:, 0:1] + r * np.cos(a)[None]).astype(np.float32)
    ys = (pts[:, 1:2] + r * np.sin(a)[None]).astype(np.float32)
    v = cv2.remap(g, xs, ys, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    s = v - v.mean(1, keepdims=True)
    sign = s > 0
    trans = (sign != np.roll(sign, 1, axis=1)).sum(1)
    contrast = v.max(1) - v.min(1)
    sym = np.abs(v - np.roll(v, n // 2, axis=1)).mean(1) / (contrast + 1e-6)  # an X-corner looks the same after a half turn
    return trans, contrast, sym


def xcorners(gray, sigma=2.0, nmax=700, min_contrast=25.0):
    """X-corner candidates: sub-pixel positions (N, 2) float32, their two edge directions (N, 2) in radians (mod pi), the smoothed image."""
    g = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), sigma)
    Ixx = cv2.Sobel(g, cv2.CV_32F, 2, 0, ksize=3)
    Iyy = cv2.Sobel(g, cv2.CV_32F, 0, 2, ksize=3)
    Ixy = cv2.Sobel(g, cv2.CV_32F, 1, 1, ksize=3)
    S = Ixy * Ixy - Ixx * Iyy
    S[S < 0] = 0
    mx = cv2.dilate(S, np.ones((9, 9), np.uint8))
    ys, xs = np.where((S == mx) & (S > 0))
    o = np.argsort(-S[ys, xs])[:nmax]
    xs, ys = xs[o], ys[o]
    h, w = gray.shape
    m = (xs > 12) & (xs < w - 12) & (ys > 12) & (ys < h - 12)
    xs, ys = xs[m], ys[m]
    pts = np.stack([xs, ys], 1).astype(np.float32)
    keep = np.ones(len(pts), bool)
    for r in (5.0, 9.0):
        t, c, s = _ring(g, pts, r)
        keep &= (t == 4) & (c > min_contrast) & (s < 0.35)
    xs, ys, pts = xs[keep], ys[keep], pts[keep]
    # edge directions: a cos^2 + 2 b sin cos + c sin^2 = 0  ->  2 phi = delta +- alpha
    a, b, c = Ixx[ys, xs], Ixy[ys, xs], Iyy[ys, xs]
    half = 0.5 * (a - c)
    delta, alpha = np.arctan2(b, half), np.arccos(np.clip(-(a + c) / (2 * np.hypot(half, b) + 1e-9), -1, 1))
    dirs = np.stack([0.5 * (delta + alpha), 0.5 * (delta - alpha)], 1)
    if len(pts):
        q = pts.reshape(-1, 1, 2).copy()
        cv2.cornerSubPix(gray, q, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 20, 0.02))
        q = q.reshape(-1, 2)
        pts = np.where((np.linalg.norm(q - pts, axis=1) < 4)[:, None], q, pts)
    return pts, dirs, g


def links(pts, dirs, smin=14.0, smax=110.0, cone=np.radians(15), agree=np.radians(25)):
    """For each corner and each of its 4 rays (+d1, +d2, -d1, -d2): index of the nearest compatible corner in the cone (-1: none), its distance."""
    N = len(pts)
    d = pts[None] - pts[:, None]  # d[p, q] = q - p
    dist = np.linalg.norm(d, axis=2)
    ang = np.arctan2(d[..., 1], d[..., 0])

    def und(x, y):  # difference of two undirected angles
        return np.abs((x - y + np.pi / 2) % np.pi - np.pi / 2)

    comp = np.ones((N, N), bool)  # both edge directions of p have a counterpart at q
    for k in (0, 1):
        comp &= np.minimum(und(dirs[:, None, k], dirs[None, :, 0]), und(dirs[:, None, k], dirs[None, :, 1])) < agree
    nb, nd = -np.ones((N, 4), int), np.zeros((N, 4))
    for r in range(4):
        ray = dirs[:, r % 2] + (np.pi if r >= 2 else 0.0)
        off = np.abs((ang - ray[:, None] + np.pi) % (2 * np.pi) - np.pi)
        dd = np.where((off < cone) & (dist > smin) & (dist < smax) & comp, dist, np.inf)
        j = dd.argmin(1)
        v = dd[np.arange(N), j]
        ok = np.isfinite(v)
        nb[ok, r], nd[ok, r] = j[ok], v[ok]
    return nb, nd


def basis(pts, nb, nd):
    """The two lattice steps (u, v) in px, from the mutual links: they run along the squares' edges to the nearest corner, so their two
    directions and their typical lengths ARE the lattice steps (no sheared, diagonal, finer or coarser pair to choose between). None if unclear."""
    N = len(pts)
    mutual = (nb >= 0) & (nb[np.where(nb >= 0, nb, 0)] == np.arange(N)[:, None, None]).any(2)
    p, r = np.nonzero(mutual)
    if len(p) < 8:
        return None
    w = pts[nb[p, r]] - pts[p]
    th = np.arctan2(w[:, 1], w[:, 0]) % np.pi
    hist = np.bincount((th / np.pi * 36).astype(int) % 36, minlength=36).astype(float)
    hist = hist + 0.5 * (np.roll(hist, 1) + np.roll(hist, -1))
    out = []
    for _ in range(2):
        k = int(np.argmax(hist))
        c = (k + 0.5) * np.pi / 36
        m = np.abs((th - c + np.pi / 2) % np.pi - np.pi / 2) < np.radians(12.5)
        if m.sum() < 4:
            return None
        v = w[m] * np.sign(w[m] @ np.array([np.cos(c), np.sin(c)]))[:, None]  # all pointing the same way
        # Links that jump over a hidden corner are 2 or 3 steps long, and where pieces hide every other corner they are the majority:
        # the step is the SHORTEST length that a fair share of the links agree on, not the median.
        L = np.linalg.norm(v, axis=1)
        step = None
        for L0 in np.sort(L):
            band = (L > 0.85 * L0) & (L < 1.18 * L0)
            if band.sum() >= max(4, 0.15 * len(L)):
                step = np.median(v[band], 0)
                break
        if step is None:
            return None
        out.append(step)
        hist[(np.arange(36)[:, None] == (k + np.arange(-8, 9))[None] % 36).any(1)] = 0  # the other direction is at least 40 degrees away
    return out[0], out[1]


def grow(pts, u, v, tol=0.3, n_seeds=3):
    """Integer lattice coordinates for as many candidates as can be reached from the best seed, stepping by (u, v) and letting the local
    step follow what is found (perspective). Returns (idx (M,), ij (M, 2))."""
    step = min(np.linalg.norm(u), np.linalg.norm(v))

    def near(q, r):
        k = int(np.argmin(np.linalg.norm(pts - q, axis=1)))
        return k if np.linalg.norm(pts[k] - q) < r else -1

    best = None
    seeds = np.argsort([-(sum(near(p + s, tol * step) >= 0 for s in (u, -u, v, -v))) for p in pts], kind="stable")[:n_seeds]
    for seed in seeds:
        coord = {int(seed): (0, 0)}
        loc = {int(seed): (u.copy(), v.copy())}
        queue = [int(seed)]
        while queue:
            k = queue.pop(0)
            lu, lv = loc[k]
            for di, dj, s in ((1, 0, lu), (-1, 0, -lu), (0, 1, lv), (0, -1, -lv)):
                n = near(pts[k] + s, tol * step)
                if n < 0 or n in coord:
                    continue
                coord[n] = (coord[k][0] + di, coord[k][1] + dj)
                act = pts[n] - pts[k]
                loc[n] = (0.5 * (lu + act * di), lv) if di else (lu, 0.5 * (lv + act * dj))
                queue.append(n)
        if best is None or len(coord) > len(best):
            best = coord
    idx = np.array(list(best.keys()), int)
    return idx, np.array([best[k] for k in idx], float).reshape(-1, 2)


def _fit(pts, idx, ij):
    """Lattice -> px homography from the grown points; then every candidate that sits on a lattice node is taken (one per node) and
    the fit repeated. Returns (H, idx, ij) or None."""
    H, _ = cv2.findHomography(ij, pts[idx].astype(np.float64), cv2.RANSAC, 2.5)
    if H is None or abs(np.linalg.det(H)) < 1e-12:
        return None
    for _ in range(3):
        Lc = cv2.perspectiveTransform(pts.reshape(-1, 1, 2).astype(np.float64), np.linalg.inv(H)).reshape(-1, 2)
        Lr = np.round(Lc)
        back = cv2.perspectiveTransform(Lr.reshape(-1, 1, 2), H).reshape(-1, 2)
        sq = np.linalg.norm(cv2.perspectiveTransform((Lr + [1, 0]).reshape(-1, 1, 2), H).reshape(-1, 2) - back, axis=1)
        ok = (np.linalg.norm(back - pts, axis=1) < 0.12 * sq) & (np.abs(Lr - np.median(ij, 0)).max(1) <= 8)
        if ok.sum() < 6:
            break
        key = {}
        for k in np.flatnonzero(ok):
            t = (int(Lr[k, 0]), int(Lr[k, 1]))
            e = np.linalg.norm(back[k] - pts[k])
            if t not in key or e < key[t][1]:
                key[t] = (k, e)
        idx = np.array([k for k, _ in key.values()])
        ij = Lr[idx]
        H2, _ = cv2.findHomography(ij, pts[idx].astype(np.float64), cv2.RANSAC, 2.0)
        if H2 is None or abs(np.linalg.det(H2)) < 1e-12:
            break
        H = H2
    return H, idx, ij


def _cells(g, H, i0, i1, j0, j1):
    """Robust brightness of lattice cells [i, i+1] x [j, j+1] for i in i0..i1-1, j in j0..j1-1 (median of 9 interior samples)."""
    ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing="ij")
    out = []
    for dx in (0.3, 0.5, 0.7):
        for dy in (0.3, 0.5, 0.7):
            p = cv2.perspectiveTransform(np.stack([ii + dx, jj + dy], -1).reshape(-1, 1, 2).astype(np.float64), H).reshape(-1, 2).astype(np.float32)
            out.append(cv2.remap(g, p[:, 0:1], p[:, 1:2], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1).reshape(-1))
    return np.median(np.array(out), 0).reshape(ii.shape)


def _window(g, H, ij):
    """Which 8x8 block of lattice cells is the board (the lattice alone leaves whole-square shifts open), and how board-like it is.

    A cell is "clear" when it differs from at least 3 of its 4 neighbours the way its parity says, by a good part of the board's contrast.
    A piece on a cell, a hand, the mat and the board's frame (same colour as its two frame neighbours) are not clear.
    """
    ci, cj = int(np.round(np.median(ij[:, 0]))), int(np.round(np.median(ij[:, 1])))
    I0, J0, N = ci - 12, cj - 12, 25
    C = _cells(g, H, I0, I0 + N, J0, J0 + N)
    valid = C >= 0
    par = (np.add.outer(np.arange(I0, I0 + N), np.arange(J0, J0 + N)) % 2) * 2.0 - 1.0
    Cp, Vp = np.pad(C, 1), np.pad(valid, 1)
    nbr = ((slice(0, -2), slice(1, -1)), (slice(2, None), slice(1, -1)), (slice(1, -1), slice(0, -2)), (slice(1, -1), slice(2, None)))
    diffs = np.array([np.where(valid & Vp[sl], par * (C - Cp[sl]), 0.0) for sl in nbr])
    pick = None
    for sign in (1.0, -1.0):  # which parity is the light one is not known
        e = np.sort(sign * diffs, axis=0)[1]  # second smallest: one bad neighbour is allowed
        s0 = float(np.median(np.sort(e.ravel())[-16:]))  # the board's contrast, from its 16 clearest cells
        if pick is None or s0 > pick[0]:
            pick = (s0, e)
    s0, e = pick
    G = (e > 0.4 * max(s0, 1e-6)).astype(float)
    Gp = np.pad(G, 1)

    def box(X, h, w):  # box(X, h, w)[a, b] = X[a:a+h, b:b+w].sum()
        S = np.cumsum(np.cumsum(np.pad(X, ((1, 0), (1, 0))), 0), 1)
        return S[h:, w:] - S[:-h, w:] - S[h:, :-w] + S[:-h, :-w]

    M = N - 7  # window positions per axis
    inside = box(G, 8, 8)
    # A side of the board is a straight line: all along it a clear cell inside, a cell that is not clear outside. A hand's outline is ragged.
    edges = (box(G * (1 - Gp[:-2, 1:-1]), 1, 8)[:M] + box(G * (1 - Gp[2:, 1:-1]), 1, 8)[7:7 + M]
             + box(G * (1 - Gp[1:-1, :-2]), 8, 1)[:, :M] + box(G * (1 - Gp[1:-1, 2:]), 8, 1)[:, 7:7 + M])
    # X-corners exist only where four squares meet: lines 1..7 of the board, never its outline.
    P = np.zeros((N + 1, N + 1))
    for i, j in (ij - [I0, J0]).astype(int):
        if 0 <= i <= N and 0 <= j <= N:
            P[i, j] += 1
    pin = box(P, 7, 7)[1:1 + M, 1:1 + M]
    score = inside + 0.5 * edges + pin - (P.sum() - pin)
    ai, bi = np.unravel_index(np.argmax(score), score.shape)
    rest = score.copy()
    rest[ai, bi] = -1e9
    margin = float(score[ai, bi] - rest.max())
    a, b, n_clear = I0 + int(ai), J0 + int(bi), int(inside[ai, bi])
    why = ("few corners" if len(ij) < 10 else "low contrast" if s0 < 15 else "few clear squares" if n_clear < 12
           else "position ambiguous" if margin < 1.0 else None)
    outer = np.array([[a, b], [a + 8, b], [a + 8, b + 8], [a, b + 8]], np.float64)
    T = np.array([[1, 0, a], [0, 1, b], [0, 0, 1]], float)
    return {"ok": why is None, "why": why, "corners": cv2.perspectiveTransform(outer.reshape(-1, 1, 2), H).reshape(-1, 2), "H": H @ T,
            "contrast": s0, "n_clear": n_clear, "window_margin": margin, "n_corners": int(len(ij))}


def find(img, max_lattices=3):
    t0 = time.time()
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    pts, dirs, g = xcorners(gray)
    out = {"ok": False, "why": "no lattice", "corners": None, "H": None, "n_candidates": len(pts), "n_corners": 0, "n_clear": 0, "contrast": 0.0, "pts": pts}
    # A scene can hold other regular patterns (a perforated plate, a keyboard, a second board). Lattices are peeled off one at a time and
    # the one that looks most like a chessboard (most clear squares in its best 8x8 block) is kept.
    rest = np.arange(len(pts))
    for _ in range(max_lattices):
        if len(rest) < 8:
            break
        P, D = pts[rest], dirs[rest]
        b = basis(P, *links(P, D))
        if b is None:
            break
        idx, ij = grow(P, *b)
        f = _fit(P, idx, ij) if len(idx) >= 6 else None
        if f is None:
            rest = np.delete(rest, idx)
            if len(idx) == 0:
                break
            continue
        H, idx, ij = f
        r = _window(g, H, ij)
        r["lattice_pts"] = P[idx]
        if r["n_clear"] > out["n_clear"] or out["corners"] is None:
            out.update(r)
        if out["ok"] and out["n_clear"] >= 24:
            break
        rest = np.delete(rest, idx)
    out["ms"] = 1000 * (time.time() - t0)
    return out
