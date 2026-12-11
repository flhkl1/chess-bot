"""Classical board detection: image -> board->image homography H (and outer corners a1,h1,h8,a8).

Strategies, tried in order:
  1. track(): refine from a prior H (last known pose / the nominal fixed-board pose). Fast, robust to pieces.
  2. global(): cv2.findChessboardCornersSB on the full 7x7 inner grid, then on smaller sub-grids
     (pieces hide the outer ranks), resolving the sub-grid's unknown offset and the 90-degree
     ambiguity by scoring every hypothesis against the signed X-corner (saddle) pattern.
Every hypothesis is finished by refine() (sub-pixel X-corners + RANSAC homography) and scored.
"""

import cv2
import numpy as np
from geometry import INNER, OUTER, apply_h, corners_from_h, resolve_180

SB_FLAGS = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE


def _gray(img):
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def _sample(gray_f, pts):
    """Bilinear intensity samples."""
    pts = np.asarray(pts, np.float32).reshape(-1, 1, 2)
    m = cv2.remap(gray_f, pts[..., 0], pts[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return m.reshape(-1)


def saddle_scores(gray_f, H, grid_pts=INNER, offs=0.22):
    """Signed X-corner score for each grid point under H. Positive means the pattern matches chess
    parity: at inner corner (i, j) the square (i, j) (upper-right in board coords) is dark iff (i+j) even.
    Returns score / local contrast, roughly in [-1, 1]."""
    g = np.asarray(grid_pts, np.float64)
    q = {}
    for sx in (-1, 1):
        for sy in (-1, 1):
            # average 3 samples per quadrant for noise robustness
            acc = 0
            for k in (0.6, 1.0, 1.4):
                acc = acc + _sample(gray_f, apply_h(H, g + [sx * offs * k, sy * offs * k]))
            q[(sx, sy)] = acc / 3
    diag = q[(1, 1)] + q[(-1, -1)]  # squares (i,j) and (i-1,j-1): same colour
    anti = q[(1, -1)] + q[(-1, 1)]
    raw = anti - diag  # >0 when the diagonal squares are darker
    # a true X-corner has both diagonal pairs matched; a board-edge T-junction (frame next to squares)
    # has one mismatched pair, which pushes |score| down to ~0.5
    contrast = np.abs(raw) + 1e-3 + np.abs(q[(1, 1)] - q[(-1, -1)]) + np.abs(q[(1, -1)] - q[(-1, 1)])
    parity = np.where(((g[:, 0] + g[:, 1]) % 2) == 0, 1.0, -1.0)  # (i+j) even -> square (i,j) dark
    return parity * raw / contrast, np.abs(raw)


def score_h(gray_f, H, min_contrast=12.0):
    s, mag = saddle_scores(gray_f, H)
    good = (s > 0.72) & (mag > min_contrast)
    bad = (s < -0.72) & (mag > min_contrast)
    return int(good.sum()) - int(bad.sum())


def refine(gray, H, iters=3, min_contrast=12.0):
    """Snap projected inner corners to sub-pixel X-corners, keep parity-consistent ones, refit H."""
    gray_u8 = _gray(gray)
    gray_f = gray_u8.astype(np.float32)
    for _ in range(iters):
        p = apply_h(H, INNER)
        # local square size in px sets the search window
        ex = np.linalg.norm(apply_h(H, INNER + [0.5, 0]) - p, axis=1)
        ey = np.linalg.norm(apply_h(H, INNER + [0, 0.5]) - p, axis=1)
        win = int(np.clip(0.45 * np.median(np.minimum(ex, ey)), 2, 15))
        h, w = gray_u8.shape
        inside = (p[:, 0] > win + 1) & (p[:, 0] < w - win - 2) & (p[:, 1] > win + 1) & (p[:, 1] < h - win - 2)
        if inside.sum() < 6:
            return H, 0
        q = p[inside].astype(np.float32).reshape(-1, 1, 2).copy()
        cv2.cornerSubPix(
            gray_u8, q, (win, win), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 30, 0.01)
        )
        q = q.reshape(-1, 2)
        src = INNER[inside]
        moved = np.linalg.norm(q - p[inside], axis=1)
        # verify each snapped point is a parity-correct X-corner (local H shifted to the new point)
        s, mag = saddle_scores(gray_f, H, src)
        ok = (s > 0.65) & (mag > min_contrast) & (moved < win * 1.2)
        if ok.sum() < 6:
            return H, int(ok.sum())
        Hn, inl = cv2.findHomography(src[ok], q[ok], cv2.RANSAC, 1.5)
        if Hn is None:
            return H, int(ok.sum())
        H = Hn
    return H, int(inl.sum())


def track(img, H_prior, iters=4):
    """Refine from a prior pose. Works while the board moved less than ~a third of a square from the prior;
    for bigger moves, detect() falls back to global search."""
    gray = _gray(img)
    H, n = refine(gray, H_prior, iters=iters)
    return H, score_h(gray.astype(np.float32), H)


def handedness(H):
    """Sign of the board->image Jacobian at the board centre. A camera above the board (image y down)
    gives a negative value; positive means a mirrored labelling, which is physically impossible."""
    c = apply_h(H, [[4, 4], [5, 4], [4, 5]])
    ex, ey = c[1] - c[0], c[2] - c[0]
    return np.sign(ex[0] * ey[1] - ex[1] * ey[0])


def _grid_hypotheses(pts, cols, rows):
    """findChessboardCornersSB returns cols*rows points row-major. Return candidate H (board->img) for
    every placement of that sub-grid inside the 7x7 inner grid, in all 4 rotations and both
    reflections (the point order can come back either way)."""
    pts = pts.reshape(rows, cols, 2).astype(np.float64)
    hyps = []
    for flip in (False, True):
        P = pts[:, ::-1] if flip else pts
        for k in range(4):
            Q = np.rot90(P, k)  # rotates the index grid
            R_, C_ = Q.shape[:2]
            if R_ > 7 or C_ > 7:
                continue
            for oj in range(1, 8 - R_ + 1):
                for oi in range(1, 8 - C_ + 1):
                    src = np.array([[oi + c, oj + r] for r in range(R_) for c in range(C_)], np.float64)
                    H, _ = cv2.findHomography(src, Q.reshape(-1, 2), 0)
                    if H is not None and handedness(H) < 0:
                        hyps.append(H)
    return hyps


SUBGRIDS = [(7, 7), (7, 5), (5, 7), (7, 4), (4, 7), (7, 3), (3, 7), (5, 5), (4, 4), (3, 3)]


def _regular(pts, cols, rows, tol=0.25):
    """Reject irregular findChessboardCornersSB output (seen on real images): the points must fit a
    homography of the ideal grid to within tol * median spacing."""
    p = pts.reshape(-1, 2).astype(np.float64)
    src = np.array([[c, r] for r in range(rows) for c in range(cols)], np.float64)
    H, _ = cv2.findHomography(src, p, 0)
    if H is None:
        return False
    res = np.linalg.norm(apply_h(H, src) - p, axis=1)
    sp = np.median(np.linalg.norm(np.diff(p.reshape(rows, cols, 2), axis=1), axis=-1))
    return np.median(res) < tol * sp


def _rot90_about_centre(k):
    a = k * np.pi / 2
    c, s = np.round(np.cos(a)), np.round(np.sin(a))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    T = np.array([[1, 0, 4], [0, 1, 4], [0, 0, 1.0]])
    Ti = np.array([[1, 0, -4], [0, 1, -4], [0, 0, 1.0]])
    return T @ R @ Ti


def best_shift(gray_f, H, max_shift=7, rotations=True, min_contrast=12.0):
    """A small detected patch fixes the lattice only up to a whole-square shift and a 90-degree relabel.
    Search all of them at once: score every corner of an extended lattice under H a single time, then take
    7x7 window sums. A shift moves the window; a 90-degree relabel flips the colour parity (a 90-degree
    relabel plus a one-square shift onto a dark board frame can otherwise look valid).
    Returns (score, H_best, (k, dx, dy))."""
    m = max_shift
    ii, jj = np.meshgrid(np.arange(1 - m, 8 + m), np.arange(1 - m, 8 + m), indexing="xy")  # rows = j
    L = np.stack([ii.ravel(), jj.ravel()], 1).astype(np.float64)
    sc, mag = saddle_scores(gray_f, H, L)
    n = 7 + 2 * m
    good = ((sc > 0.72) & (mag > min_contrast)).reshape(n, n).astype(np.int32)
    bad = ((sc < -0.72) & (mag > min_contrast)).reshape(n, n).astype(np.int32)

    def win(a):
        c = np.pad(a.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
        return c[7:, 7:] - c[:-7, 7:] - c[7:, :-7] + c[:-7, :-7]  # (2m+1, 2m+1), index [ey+m, ex+m]

    D = win(good) - win(bad)
    best = (int(D[m, m]), H, (0, 0, 0))
    for ey in range(-m, m + 1):
        for ex in range(-m, m + 1):
            for sign in (1, -1) if rotations else (1,):
                par = -1 if (ex + ey) % 2 else 1  # odd shifts flip parity too
                val = sign * par * int(D[ey + m, ex + m])
                if val > best[0]:
                    # sign -1 means the labelling must be turned 90 degrees (parity flip)
                    k = 0 if sign == 1 else 1
                    R = _rot90_about_centre(k)
                    Rl = R[:2, :2]
                    d = np.linalg.solve(Rl, np.array([ex, ey], float))  # R_k d = e
                    Ht = H @ R @ np.array([[1, 0, d[0]], [0, 1, d[1]], [0, 0, 1.0]])
                    best = (val, Ht, (k, int(round(d[0])), int(round(d[1]))))
    return best


SB_PLAIN = cv2.CALIB_CB_NORMALIZE_IMAGE
CLASSIC_FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE


def _grid_finders(tries):
    """Corner-grid finders tried in order until one returns a regular grid. The exhaustive/accuracy SB
    flags miss the full grid on clean, sharp renders (simulator frames) where plain SB or the classic
    quad-based finder succeed, so those run as fallbacks before dropping to smaller sub-grids."""
    for _ in range(tries):  # findChessboardCornersSB is not deterministic in some OpenCV builds
        yield lambda im, pat: cv2.findChessboardCornersSB(im, pat, flags=SB_FLAGS)
    yield lambda im, pat: cv2.findChessboardCornersSB(im, pat, flags=SB_PLAIN)
    yield lambda im, pat: cv2.findChessboardCorners(im, pat, flags=CLASSIC_FLAGS)


EXIT_SCORE = 40  # of 49 inner corners


def global_detect(img, max_patterns=None, tries=2, keep=4, max_side=800):
    gray = _gray(img)
    gray_f = gray.astype(np.float32)
    sc = min(1.0, max_side / max(gray.shape))  # coarse grid search on a smaller image; refine at full res
    small = cv2.resize(gray, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA) if sc < 1 else gray
    cands = []
    for cols, rows in SUBGRIDS[:max_patterns]:
        for find in _grid_finders(tries):
            ok, pts = find(small, (cols, rows))
            if not (ok and _regular(pts, cols, rows)):
                continue
            pts = (pts.reshape(-1, 2) + 0.5) / sc - 0.5
            best_here = -999
            for H in _grid_hypotheses(pts, cols, rows):
                Hr, _ = refine(gray, H, iters=2)
                s = score_h(gray_f, Hr)
                cands.append((s, Hr, (cols, rows)))
                best_here = max(best_here, s)
            # A regular grid can still be aliased (e.g. a 2-square lattice running along the frame), in
            # which case none of its hypotheses lands on real X-corners: try the next finder instead.
            if best_here >= 0.6 * cols * rows:
                break
        # Stop once the best grid so far, at its best whole-square shift / 90-degree relabel, lands on
        # nearly every X-corner. On real frames the arm hides a few corners, so the right grid tops out
        # around 43-44 of 49 and a fixed 45 never triggered: every remaining pattern was searched.
        if cands and best_shift(gray_f, max(cands, key=lambda c: c[0])[1])[0] >= EXIT_SCORE:
            break
    if not cands:
        return None, -999, None
    cands.sort(key=lambda c: -c[0])
    # finish the global top `keep` plus the top 2 of every pattern: an aliased large grid can outrank
    # a correct small one before the shift search, so each pattern gets a chance
    shortlist, per_pat = list(cands[:keep]), {}
    for c in cands[keep:]:
        if per_pat.get(c[2], 0) < 2:
            shortlist.append(c)
        per_pat[c[2]] = per_pat.get(c[2], 0) + 1
    best = (None, -999, None)
    for _score, H, pat in shortlist:
        s2, H2, sh = best_shift(gray_f, H)
        if sh != (0, 0, 0):
            H2, _ = refine(gray, H2, iters=3)
            s2 = score_h(gray_f, H2)
        if s2 > best[1]:
            best = (H2, s2, pat)
    return best


def detect(img, H_prior=None, ref_corners=None, min_score=15):
    """Main entry. Returns dict(ok, H, corners[a1,h1,h8,a8], score, method)."""
    gray = _gray(img)
    cand = []
    if H_prior is not None:
        H, s = track(gray, H_prior)
        cand.append((s, H, "track"))
        if ref_corners is None:
            ref_corners = corners_from_h(H_prior)
    if not cand or cand[0][0] < 40:
        H, s, pat = global_detect(gray)
        if H is not None:
            cand.append((s, H, f"global{pat}"))
    if not cand:
        return {"ok": False, "H": None, "corners": None, "score": -999, "method": "none"}
    s, H, method = max(cand, key=lambda c: c[0])
    corners = resolve_180(corners_from_h(H), ref_corners)
    H = cv2.getPerspectiveTransform(OUTER.astype(np.float32), corners.astype(np.float32))
    return {"ok": s >= min_score, "H": H, "corners": corners, "score": s, "method": method}
