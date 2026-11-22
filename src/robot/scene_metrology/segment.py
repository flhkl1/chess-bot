"""Piece masks without a trained model: a per-scene, self-supervised colour classifier.

The start position is known (FEN), so the image position of every piece's vertical axis is known (square centre + board plane
from the board model). Pixels on those axes at 3-13 mm above the base are certainly PIECE pixels of that colour; pixels on empty
squares (ranks 3-6), on the frame beside them and on the table beside the board are certainly BACKGROUND. A nearest-neighbour
classifier in Lab trained on those samples labels the region of interest. A colour class whose leave-one-out accuracy is low
(black pieces on a black board, ivory on cream ...) is reported as inseparable and is not used. Needs numpy, scipy and cv2 only."""
from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial import cKDTree

from .lathe import FastCam, draw_piece

Z_POS = (3.0, 6.0, 9.0, 12.0, 15.0, 18.0)                   # mm above the base: inside every piece (smallest set: 19 mm pawn)
LAT = (0.0, 2.5, -2.5, 5.0, -5.0)                          # lateral offsets (mm, along the image-horizontal direction of the board)
PIECE_R, PIECE_H = 28.0, 140.0
RATIO = 1.0                                     # piece if nearer to the piece samples than to the background samples: a 50 % mixed edge pixel is the boundary                  # generous envelope for the region of interest


def to_lab(img):
    return cv2.cvtColor(img, cv2.COLOR_RGB2LAB).astype(np.float32)


def _sample(lab, cam: FastCam, X, rad=1):
    px, z = cam.project(np.atleast_2d(X))
    out, keep = [], []
    H, W = lab.shape[:2]
    for i, (u, v) in enumerate(np.round(px).astype(int)):
        if z[i] > 0 and rad <= u < W - rad and rad <= v < H - rad:
            out.append(lab[v - rad:v + rad + 1, u - rad:u + rad + 1].reshape(-1, 3).mean(0))
            keep.append(i)
    return np.array(out).reshape(-1, 3), keep


def _trim(S, k=3.0, floor=14.0):
    """Drop samples far from the group median (occluders, highlights)."""
    if len(S) < 6:
        return S
    med = np.median(S, 0)
    d = np.linalg.norm(S - med, axis=1)
    mad = np.median(d) + 1e-6
    return S[d <= max(k * 1.48 * mad, floor)]


def roi_mask(cam: FastCam, centres_mm, z0):
    m = np.zeros((cam.size[1], cam.size[0]), np.uint8)
    for c in centres_mm:
        draw_piece(m, cam, c[0], c[1], z0, [0.0, PIECE_H], [PIECE_R, PIECE_R])
    m = (m > 0).astype(np.uint8)
    return cv2.dilate(m, np.ones((9, 9), np.uint8)).astype(bool)


def segment(img, cam: FastCam, board, pieces, rng=None, k=5, return_samples=False, occupied=None):
    """img RGB uint8; board = BoardModel (mm); pieces = [dict(name, letter, white(bool), square)].
    `occupied` = set of occupied squares (default: the pieces' squares); empty squares are the background samples. Returns dict(masks={'w': bool HxW, 'b': ...}, roi, sep={'w': acc, 'b': acc}, n_train={...})."""
    lab = to_lab(img)
    occ = set(occupied) if occupied is not None else {p["square"] for p in pieces}
    z0 = board.top_surface_z_mm
    fd, rd = np.array(board.files_dir), np.array(board.ranks_dir)
    S = board.square_mm
    cen = {p["name"]: board.square_center(p["square"]) for p in pieces}
    roi = roi_mask(cam, list(cen.values()), z0)
    # ---- positives per piece colour
    pos = {"w": [], "b": []}
    for p in pieces:
        c = cen[p["name"]]
        pts = [c + np.array([l * fd[0], l * fd[1], 0.0]) * 1.0 + np.array([0, 0, z]) for z in Z_POS for l in LAT]
        s, _ = _sample(lab, cam, np.array(pts))
        pos["w" if p["white"] else "b"].append(s)
    pos = {c: _trim(np.concatenate(v, 0)) if v else np.zeros((0, 3), np.float32) for c, v in pos.items()}
    # ---- negatives: empty squares (ranks 3-6), frame and table beside ranks 3-6
    sq_pts, parity = [], []
    for f in range(8):
        for r in range(8):
            cc = board.square_center("abcdefgh"[f] + str(r + 1))
            if "abcdefgh"[f] + str(r + 1) not in occ:                # empty squares: the whole square
                offs = [(a_, b_) for a_ in (-0.3, -0.15, 0, 0.15, 0.3) for b_ in (-0.3, 0, 0.3)]
            else:                                                     # occupied squares: only the four corners, outside any piece's base
                offs = [(a_, b_) for a_ in (-0.44, 0.44) for b_ in (-0.44, 0.44)]
            for a_, b_ in offs:
                sq_pts.append(cc + (a_ * fd + b_ * rd) * S)
                parity.append((f + r) % 2)
    sqS, sq_keep = _sample(lab, cam, np.array(sq_pts))
    parity = np.array(parity)
    negs = []
    for par in (0, 1):
        negs.append(_trim(sqS[parity[sq_keep] == par]))
    border = board.border_mm if board.border_mm else 20.0
    side_pts = []
    for sgn in (-1, 1):
        for r in range(2, 6):
            for t in np.linspace(0.15, 0.85, 4):                       # frame strip
                c0 = board.square_center("a" + str(r + 1) if sgn < 0 else "h" + str(r + 1))
                side_pts.append(c0 + sgn * (0.5 * S + t * border) * fd)
    frameS, _ = _sample(lab, cam, np.array(side_pts))
    negs.append(_trim(frameS))
    tab_pts = []
    for sgn in (-1, 1):
        for r in range(2, 6):
            for d in (25.0, 50.0, 90.0):
                c0 = board.square_center("a" + str(r + 1) if sgn < 0 else "h" + str(r + 1))
                tab_pts.append(c0 + sgn * (0.5 * S + border + d) * fd - np.array([0, 0, z0]))
    tabS, _ = _sample(lab, cam, np.array(tab_pts))
    negs.append(_trim(tabS))
    rng = rng or np.random.default_rng(0)
    far = ~cv2.dilate(roi.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)      # outside the piece region: never a piece
    fy, fx = np.nonzero(far)
    sel = rng.choice(len(fy), size=min(700, len(fy)), replace=False)
    negs.append(lab[fy[sel], fx[sel]])
    neg = np.concatenate([n for n in negs if len(n)], 0)
    out = dict(masks={}, roi=roi, sep={}, n_train={"neg": len(neg)})
    ys, xs = np.nonzero(roi)
    X = lab[ys, xs]
    tn = cKDTree(neg)
    dn, _ = tn.query(X, k=min(3, len(neg)))
    dn = dn if dn.ndim == 1 else dn.mean(1)
    for col in ("w", "b"):
        P = pos[col]
        out["n_train"][col] = len(P)
        if len(P) < 8:
            out["sep"][col] = 0.0
            out["masks"][col] = np.zeros_like(roi)
            continue
        tp = cKDTree(P)
        # leave-one-out separability: each positive must be closer to positives than to negatives; each negative the reverse
        dpp, _ = tp.query(P, k=2)
        dpn, _ = tn.query(P, k=1)
        accp = np.mean(dpp[:, 1] < dpn)
        dnp, _ = tp.query(neg, k=1)
        dnn, _ = tn.query(neg, k=2)
        accn = np.mean(dnn[:, 1] < dnp)
        out["sep"][col] = float(0.5 * (accp + accn))
        dp, _ = tp.query(X, k=min(3, len(P)))
        dp = dp if dp.ndim == 1 else dp.mean(1)
        m = np.zeros_like(roi)
        m[ys, xs] = (dp < RATIO * dn) & (dp < 45.0)
        m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)            # fill holes (highlights, shading), drop specks
        m = np.zeros_like(m)
        for c in cs:
            if cv2.contourArea(c) >= 40:
                cv2.drawContours(m, [c], -1, 1, thickness=-1)
        m = m.astype(bool) & roi
        out["masks"][col] = m
    return out
