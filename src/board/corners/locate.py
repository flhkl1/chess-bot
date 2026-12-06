"""Board lattice from the corner model's detections (in place of lattice.xcorners' hand-made saddle test).

find_learned(img, pts): lattice.find on the model's corners: the whole-board answer (H from board squares to px, which 8x8 block).
local_lattice(img, pts): only the lattice: H from lattice coordinates (arbitrary origin, whole-square and symmetry ambiguity left open)
  to px, for close views that show a few squares; the integer part comes from elsewhere (the hover view, the previous frame, the fixed
  cameras).
Both try the image at full and at half size, because lattice.links only links corners 14 to 110 px apart.
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import lattice as LT  # noqa: E402


def hessian_dirs(g, pts):
    """The two edge directions at each point (radians, mod pi), from the Hessian of the smoothed image, as lattice.xcorners does."""
    Ixx = cv2.Sobel(g, cv2.CV_32F, 2, 0, ksize=3)
    Iyy = cv2.Sobel(g, cv2.CV_32F, 0, 2, ksize=3)
    Ixy = cv2.Sobel(g, cv2.CV_32F, 1, 1, ksize=3)
    h, w = g.shape
    xs = np.clip(np.round(pts[:, 0]).astype(int), 0, w - 1)
    ys = np.clip(np.round(pts[:, 1]).astype(int), 0, h - 1)
    a, b, c = Ixx[ys, xs], Ixy[ys, xs], Iyy[ys, xs]
    half = 0.5 * (a - c)
    delta, alpha = np.arctan2(b, half), np.arccos(np.clip(-(a + c) / (2 * np.hypot(half, b) + 1e-9), -1, 1))
    return np.stack([0.5 * (delta + alpha), 0.5 * (delta - alpha)], 1)


def _prep(img, pts, s):
    im = img if s == 1 else cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    gray = im if im.ndim == 2 else cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    sigma = 2.0 * max(s, 0.5)
    g = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), sigma)
    p = (np.asarray(pts, np.float32)[:, :2] * s).astype(np.float32)
    return im, g, p, hessian_dirs(g, p)


def find_learned(img, pts, scales=(1.0, 0.5)):
    best = None
    for s in scales:
        im, g, p, d = _prep(img, pts, s)
        orig = LT.xcorners
        LT.xcorners = lambda _gray, _p=p, _d=d, _g=g: (_p, _d, _g)
        try:
            r = LT.find(im)
        finally:
            LT.xcorners = orig
        if r.get("H") is not None:
            r["H"] = np.diag([1 / s, 1 / s, 1.0]) @ r["H"]
            r["corners"] = r["corners"] / s
        r["scale"] = s
        if r["ok"]:
            return r
        if best is None or r.get("n_corners", 0) > best.get("n_corners", 0):
            best = r
    return best


def local_lattice(img, pts, scales=(1.0, 0.5), min_pts=5):
    """{"ok", "H" (lattice coords -> px), "ij" (lattice coords of the inliers), "pts" (their px), "rms" (px)} or ok False."""
    best = {"ok": False, "n": 0}
    for s in scales:
        im, g, p, d = _prep(img, pts, s)
        if len(p) < min_pts:
            continue
        b = LT.basis(p, *LT.links(p, d))
        if b is None:
            continue
        idx, ij = LT.grow(p, *b)
        f = LT._fit(p, idx, ij) if len(idx) >= min_pts else None
        if f is None:
            continue
        H, idx, ij = f
        H = np.diag([1 / s, 1 / s, 1.0]) @ H
        q = cv2.perspectiveTransform(np.asarray(ij, np.float64).reshape(-1, 1, 2), H).reshape(-1, 2)
        P = p[idx] / s
        rms = float(np.sqrt(np.mean(np.sum((q - P) ** 2, 1))))
        if len(idx) > best["n"]:
            best = {"ok": True, "n": int(len(idx)), "H": H, "ij": np.asarray(ij), "pts": P, "rms": rms, "scale": s}
    return best
