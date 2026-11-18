# ruff: noqa: E741, SIM115, B007, B905, F841
"""Datasets + augmentation for the synthetic chess pipeline (training-time lens, photometric, geometric jitter).

Two datasets read the Blender renders (labels.jsonl + img/ + mask/):
  BoardDataset  : 512x512 letterboxed image -> 2 heatmap channels at stride 4 (all 81 grid intersections, 4 outer corners)
  SquareDataset : canonical 640x640 top-down canvas of the board (+headroom) -> per-square type / side / occluded labels

Canvas convention (S = 56 px per square): board spans x in [1.71,9.71] squares, y in [2.7,10.7]; the top edge of the canvas
is the board edge that is farthest up in the image ("top = away from the camera"). The 4-fold rotation of the board
(which corner is a1) is therefore NOT known to the square net; `canvas_perm` maps canvas cells <-> chess squares.
"""

import json
import os
import sys

import cv2
import numpy as np
import torch
from torch.utils.data import Dataset

sys.path.insert(0, os.path.dirname(__file__))
from common import board_to_world, project, square_labels

S = 56
CANVAS = 640
MARG_X, MARG_TOP = (CANVAS / S - 8) / 2, 2.7  # v2: tall pieces lean up to ~3 squares in real photos
OUTER = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float64)  # a1 h1 h8 a8


# ------------------------------------------------------------------------------------------------
# canonical canvas
# ------------------------------------------------------------------------------------------------
def canonical_quad(corners):
    """corners: (4,2) image px in (a1,h1,h8,a8) order. Returns (quad[TL,TR,BR,BL] in image px, i) where the canvas
    top edge is the image-highest edge. Works for any orientation of the board in the image."""
    c = np.asarray(corners, float)
    area = 0.5 * np.sum(c[:, 0] * np.roll(c[:, 1], -1) - np.roll(c[:, 0], -1) * c[:, 1])
    if (
        area > 0
    ):  # image coords have y down: area>0 means clockwise visually -> the cyclic order would be mirrored
        raise ValueError("corner order is mirrored")
    mids = [(c[i] + c[(i + 1) % 4]) / 2 for i in range(4)]
    i = int(np.argmin([m[1] for m in mids]))  # edge i->i+1 is the top edge (traversed right-to-left)
    return np.array([c[(i + 1) % 4], c[i], c[(i + 3) % 4], c[(i + 2) % 4]]), i


def order_ccw_visual(c):
    """Order 4 points so the cyclic order matches (a1,h1,h8,a8): negative shoelace area in image coordinates."""
    c = np.asarray(c, float)
    ctr = c.mean(0)
    ang = np.arctan2(c[:, 1] - ctr[1], c[:, 0] - ctr[0])
    c = c[np.argsort(ang)]  # increasing angle with y down = clockwise visually
    return c[::-1].copy()


def canvas_perm(i):
    """cell (rc, cc) in the canvas -> chess square index r*8+f, for top-edge index i (see canonical_quad)."""
    TL, TR, BL = OUTER[(i + 1) % 4], OUTER[i], OUTER[(i + 2) % 4]
    perm = np.zeros(64, np.int64)
    for rc in range(8):
        for cc in range(8):
            p = TL + (cc + 0.5) / 8 * (TR - TL) + (rc + 0.5) / 8 * (BL - TL)
            perm[rc * 8 + cc] = int(p[1]) * 8 + int(p[0])
    return perm


CANVAS_QUAD = np.array(
    [
        [MARG_X * S, MARG_TOP * S],
        [(MARG_X + 8) * S, MARG_TOP * S],
        [(MARG_X + 8) * S, (MARG_TOP + 8) * S],
        [MARG_X * S, (MARG_TOP + 8) * S],
    ],
    np.float32,
)


def warp_canvas(img, quad, lens=None, flags=cv2.INTER_LINEAR):
    """Warp image so quad [TL,TR,BR,BL] (px in the possibly lens-distorted image) fills the canvas board area.
    lens = (K, dist) of the distortion that was applied to the clean source `img`; None = img is the image itself."""
    Hq = cv2.getPerspectiveTransform(CANVAS_QUAD, np.asarray(quad, np.float32))  # canvas -> image
    if lens is None:
        return cv2.warpPerspective(img, Hq, (CANVAS, CANVAS), flags=flags | cv2.WARP_INVERSE_MAP)
    K, dist = lens
    gy, gx = np.mgrid[0:CANVAS, 0:CANVAS].astype(np.float64)
    pts = np.stack([gx.ravel() + 0.5, gy.ravel() + 0.5, np.ones(CANVAS * CANVAS)], 0)
    q = Hq @ pts
    q = (q[:2] / q[2:]).T.reshape(-1, 1, 2)
    src = cv2.undistortPoints(q, K, dist, P=K).reshape(CANVAS, CANVAS, 2).astype(np.float32) - 0.5
    return cv2.remap(img, src[..., 0], src[..., 1], flags, borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def distort_pts(pts, K, Kl, dist):
    """Forward radial model (same polynomial as cv2): clean px (camera K) -> distorted px (lens camera Kl)."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    xn = (pts[:, 0] - K[0, 2]) / K[0, 0]
    yn = (pts[:, 1] - K[1, 2]) / K[1, 1]
    f, cx, cy = Kl[0, 0], Kl[0, 2], Kl[1, 2]
    r2 = xn**2 + yn**2
    k1, k2 = dist[0], dist[1]
    s = 1 + k1 * r2 + k2 * r2**2
    return np.stack([xn * s * f + cx, yn * s * f + cy], 1)


def sample_lens(rng, W, H, K):
    if rng.random() < 0.35:
        return K.copy(), np.zeros(5)
    for _ in range(20):
        k1, k2 = rng.uniform(-0.35, 0.3), rng.uniform(-0.12, 0.12)
        rr = np.linspace(0, 1.4, 50)
        if np.all(1 + 3 * k1 * rr**2 + 5 * k2 * rr**4 > 0.15):
            break
    else:
        k1 = k2 = 0.0
    K2 = K.copy()
    K2[0, 2] += rng.uniform(-0.06, 0.06) * W
    K2[1, 2] += rng.uniform(-0.06, 0.06) * H
    return K2, np.array([k1, k2, 0, 0, 0.0])


# ------------------------------------------------------------------------------------------------
# photometric augmentation
# ------------------------------------------------------------------------------------------------
def photometric(img, rng, strength=1.0):
    x = img.astype(np.float32) / 255.0
    g = np.exp(rng.uniform(-0.3, 0.3) * strength)
    x = np.clip(x, 0, 1) ** g
    x = (
        x
        * np.exp(rng.normal(0, 0.12 * strength, 3)).astype(np.float32)[None, None]
        * np.exp(rng.uniform(-0.25, 0.25) * strength)
    )
    gray = x.mean(2, keepdims=True)
    x = gray + (x - gray) * np.exp(rng.uniform(-0.5, 0.4) * strength)
    x = (x - 0.5) * np.exp(rng.uniform(-0.3, 0.3) * strength) + 0.5
    if rng.random() < 0.4:  # smooth illumination gradient / shadow
        h, w = x.shape[:2]
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        a = rng.uniform(0, 2 * np.pi)
        d = (np.cos(a) * (xx / w - 0.5) + np.sin(a) * (yy / h - 0.5)) * rng.uniform(1, 4)
        x = x * (1 + rng.uniform(0.1, 0.5) * np.tanh(d))[..., None]
    if rng.random() < 0.3:  # vignette
        h, w = x.shape[:2]
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        r2 = (xx / w - 0.5) ** 2 + (yy / h - 0.5) ** 2
        x = x * (1 - rng.uniform(0.1, 0.6) * r2 * 2)[..., None]
    x = np.clip(x, 0, 1)
    u = rng.random()
    if u < 0.35:
        s = rng.uniform(0.3, 2.0)
        x = cv2.GaussianBlur(x, (0, 0), s)
    elif u < 0.5:
        k = int(rng.integers(3, 12))
        ker = np.zeros((k, k), np.float32)
        ker[k // 2] = 1
        M = cv2.getRotationMatrix2D((k / 2 - 0.5, k / 2 - 0.5), rng.uniform(0, 180), 1)
        ker = cv2.warpAffine(ker, M, (k, k))
        x = cv2.filter2D(x, -1, ker / max(ker.sum(), 1e-6))
    if rng.random() < 0.3:  # low-res round trip
        h, w = x.shape[:2]
        f = rng.uniform(0.35, 0.8)
        x = cv2.resize(
            cv2.resize(x, (max(int(w * f), 8), max(int(h * f), 8)), interpolation=cv2.INTER_AREA), (w, h)
        )
    if rng.random() < 0.8:
        sig = rng.uniform(0.003, 0.05) * strength
        x = x + rng.normal(0, 1, x.shape).astype(np.float32) * sig * (0.4 + x)
    x = (np.clip(x, 0, 1) * 255).astype(np.uint8)
    if rng.random() < 0.7:
        q = int(rng.integers(25, 96))
        ok, enc = cv2.imencode(".jpg", x, [cv2.IMWRITE_JPEG_QUALITY, q])
        x = cv2.imdecode(enc, cv2.IMREAD_COLOR)
    return x


# ------------------------------------------------------------------------------------------------
# record loading
# ------------------------------------------------------------------------------------------------
def read_labels(root):
    return [json.loads(line) for line in open(os.path.join(root, "labels.jsonl"))]


def load_rec(root, r):
    img = cv2.imread(os.path.join(root, "img", f"{r['id']:06d}.jpg"))
    mask = None
    if r["mask"]:
        m = cv2.imread(os.path.join(root, "mask", f"{r['id']:06d}.png"), cv2.IMREAD_UNCHANGED)
        mask = m[..., 3]
    return img, mask


def grid_img(r):
    xs, ys = np.meshgrid(np.arange(9), np.arange(9))
    pts = np.c_[xs.ravel(), ys.ravel()].astype(float)
    return project(r, board_to_world(pts))  # (81,2), index j*9+i


# ------------------------------------------------------------------------------------------------
# BoardDataset
# ------------------------------------------------------------------------------------------------
IN = 512
OUT = IN // 4


def heatmaps(pts81, corners4, sigma0=1.7, sigma1=2.2):
    hm = np.zeros((2, OUT, OUT), np.float32)
    yy, xx = np.mgrid[0:OUT, 0:OUT].astype(np.float32)
    for ch, pts, sg in ((0, pts81, sigma0), (1, corners4, sigma1)):
        for x, y in pts:
            cx, cy = (x - 1.5) / 4.0, (y - 1.5) / 4.0
            if -2 < cx < OUT + 2 and -2 < cy < OUT + 2:
                hm[ch] = np.maximum(hm[ch], np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * sg**2)))
    return hm


def letterbox_map(W, H, rng, train, lo=-0.25, hi=0.45):
    """Affine A: source(distorted image) px -> 512 input px. Random scale/shift (board may be anywhere)."""
    s = IN / max(W, H)
    if train:
        s *= np.exp(rng.uniform(lo, hi))
    cx = W / 2 + rng.uniform(-0.2, 0.2) * W * (1 if train else 0)
    cy = H / 2 + rng.uniform(-0.2, 0.2) * H * (1 if train else 0)
    A = np.array([[s, 0, IN / 2 - s * cx], [0, s, IN / 2 - s * cy]])
    if train and rng.random() < 0.3:  # rotate the image (camera roll)
        a = rng.uniform(-np.pi, np.pi) if rng.random() < 0.3 else rng.normal(0, 0.15)
        R = cv2.getRotationMatrix2D((IN / 2, IN / 2), np.degrees(a), 1.0)
        A = R @ np.vstack([A, [0, 0, 1]])
    return A


class BoardDataset(Dataset):
    def __init__(self, roots_recs, train=True, seed=0, size=None):
        self.items = roots_recs
        self.train = train
        self.seed = seed
        self.size = size or len(self.items)

    def __len__(self):
        return self.size

    def __getitem__(self, k):
        rng = np.random.default_rng(
            (self.seed, k, np.random.randint(1 << 30)) if self.train else (self.seed, k)
        )
        root, r = self.items[k % len(self.items)]
        img, _ = load_rec(root, r)
        H, W = img.shape[:2]
        K = np.array(r["K"])
        Kl, dist = sample_lens(rng, W, H, K) if self.train else (K, np.zeros(5))
        A = letterbox_map(W, H, rng, self.train)
        Ai = cv2.invertAffineTransform(A)
        gy, gx = np.mgrid[0:IN, 0:IN].astype(np.float64)
        q = np.stack([gx.ravel() + 0.5, gy.ravel() + 0.5, np.ones(IN * IN)], 0)
        p = (Ai @ q).T.reshape(-1, 1, 2)  # distorted source px
        src = cv2.undistortPoints(p, Kl, dist, P=K).reshape(IN, IN, 2).astype(np.float32) - 0.5
        pad = rng.integers(0, 255, 3).tolist() if self.train else [114, 114, 114]
        out = cv2.remap(
            img, src[..., 0], src[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=pad
        )
        g = grid_img(r)
        g = distort_pts(g, K, Kl, dist) if self.train else g
        g = (A[:, :2] @ g.T).T + A[:, 2]
        corners = g[[0, 8, 80, 72]]
        if self.train:
            out = photometric(out, rng)
            if rng.random() < 0.5:
                out = out[:, ::-1]
                g = g.copy()
                g[:, 0] = IN - g[:, 0]
                corners = g[[0, 8, 80, 72]]
        hm = heatmaps(g, corners)
        x = torch.from_numpy(np.ascontiguousarray(out)).permute(2, 0, 1).float() / 255.0
        return (x - 0.5) / 0.25, torch.from_numpy(hm)


# ------------------------------------------------------------------------------------------------
# SquareDataset
# ------------------------------------------------------------------------------------------------
def srgb(c):
    return np.clip(np.asarray(c, float), 0, 1) ** (1 / 2.2)


def occluded_cells(mask_canvas):
    """mask_canvas: (640,640) float 0..1 occluder coverage in canvas px. Returns (64,) coverage of each cell's
    'piece column' (cell footprint plus 0.8 squares of headroom, 80% of its width)."""
    out = np.zeros(64, np.float32)
    ii = cv2.integral(mask_canvas.astype(np.float32))
    for rc in range(8):
        for cc in range(8):
            x0 = int((MARG_X + cc + 0.1) * S)
            x1 = int((MARG_X + cc + 0.9) * S)
            y1 = int((MARG_TOP + rc + 1) * S)
            y0 = int((MARG_TOP + rc - 0.8) * S)
            a = ii[y1, x1] - ii[y0, x1] - ii[y1, x0] + ii[y0, x0]
            out[rc * 8 + cc] = a / ((x1 - x0) * (y1 - y0))
    return out


class SquareDataset(Dataset):
    def __init__(self, roots_recs, train=True, seed=0, jitter_sq=0.05, size=None):
        self.items = roots_recs
        self.train = train
        self.seed = seed
        self.jit = jitter_sq
        self.size = size or len(self.items)

    def __len__(self):
        return self.size

    def __getitem__(self, k):
        rng = np.random.default_rng(
            (self.seed, k, np.random.randint(1 << 30)) if self.train else (self.seed, k)
        )
        root, r = self.items[k % len(self.items)]
        img, mask = load_rec(root, r)
        H, W = img.shape[:2]
        K = np.array(r["K"])
        Kl, dist = sample_lens(rng, W, H, K) if self.train else (K, np.zeros(5))
        g = grid_img(r)
        c = distort_pts(g[[0, 8, 80, 72]], K, Kl, dist) if self.train else g[[0, 8, 80, 72]]
        quad, i = canonical_quad(c)
        if self.train:  # simulate board-detector error
            sq_px = np.linalg.norm(quad[1] - quad[0]) / 8
            sg = self.jit * (3.0 if rng.random() < 0.15 else 1.0)
            quad = quad + rng.normal(0, sg * sq_px, quad.shape)
        lens = (Kl, dist) if self.train else None
        canvas = warp_canvas(img, quad, lens)
        occ_cov = np.zeros(64, np.float32)
        if mask is not None:
            mc = warp_canvas(mask, quad, lens)
            occ_cov = occluded_cells(mc.astype(np.float32) / 255.0)
        if self.train:
            canvas = photometric(canvas, rng, 0.8)
        perm = canvas_perm(i)
        typ, side = square_labels(r)
        typ_c, side_c = typ[perm], side[perm]
        cols = np.array([srgb(r["colors"][s]) for s in (0, 1)])
        lum_side = cols @ np.array([0.114, 0.587, 0.299])  # BGR weights irrelevant: cols are RGB -> use below
        lum_side = cols @ np.array([0.2126, 0.7152, 0.0722])
        lum_c = np.where(side_c >= 0, lum_side[np.clip(side_c, 0, 1)], 0.0).astype(np.float32)
        x = torch.from_numpy(np.ascontiguousarray(canvas)).permute(2, 0, 1).float() / 255.0
        return {
            "x": (x - 0.5) / 0.25,
            "type": torch.from_numpy(typ_c),
            "side": torch.from_numpy(side_c),
            "lum": torch.from_numpy(lum_c),
            "occ": torch.from_numpy((occ_cov > 0.3).astype(np.float32)),
            "occ_cov": torch.from_numpy(occ_cov),
        }
