# ruff: noqa: SIM115
"""Real-photo datasets (ChessReD2K) for BoardNet and SquareNet: same canvas/heatmap conventions as src/pieces/data.py,
labels from the human-labelled corners and piece annotations. Reads the 1536 px cache (cache_images.py).
NO synthetic data and no synthetic-pretrained weights are involved: train_real.py starts from ImageNet."""

import json
import os
import sys

import cv2
import numpy as np
import torch
from torch.utils.data import Dataset

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "data"), os.path.join(HERE, "..", "..", "board")]
from chessred import ChessReD
from data import IN, canonical_quad, canvas_perm, distort_pts, heatmaps, letterbox_map, photometric, sample_lens, warp_canvas
from geometry import apply_h, h_from_corners

CACHE = "data/pieces/real/img1536"
ANGLES = "results/pieces/real/chessred2k_angles.json"
LATTICE = np.array([[i, j] for j in range(9) for i in range(9)], np.float64)  # index j*9+i like data.grid_img


class RealIndex:
    """Splits, angles and (cached) labels of ChessReD2K."""

    def __init__(self, root="data/chessred"):
        self.ds = ChessReD(root)
        self.ang = {a["iid"]: a for a in json.load(open(ANGLES))}
        self.corners = {i: np.asarray(self.ds.oriented_corners(i), float) * 0.5 for i in sorted(self.ds.corners)}  # 1536 px
        self.labels = {i: self.ds.labels(i) for i in self.corners}

    def split(self, name, elev_lt=None, white_half=False):
        ids = [i for i in self.ds.split_ids(f"chessred2k/{name}") if i in self.corners]
        if elev_lt is not None:
            ids = [i for i in ids if self.ang[i]["elev"] < elev_lt]
        if white_half:
            ids = [i for i in ids if self.ang[i]["az"] < 90 or self.ang[i]["az"] >= 270]
        return sorted(ids)

    def K(self, iid):
        f = self.ang[iid]["f"] * 0.5
        return np.array([[f, 0, 768.0], [0, f, 768.0], [0, 0, 1.0]])


_CLIPS = {}


def load(iid):
    return cv2.imread(f"{CACHE}/{iid}.jpg")


def get_item(idx, item):
    """item = photo id, or a generated-view tuple (photo id, elevation, azimuth, distance in squares): the photo is warped by the
    homography of the board plane into the requested virtual camera (src/pieces/real/views.py). Returns (iid, image, corners a1,h1,h8,a8 in px,
    81 grid points (index j*9+i), K)."""
    if isinstance(item, dict):  # multi-style frame (src/pieces/multiset): {"path", "corners" a1,h1,h8,a8 px}
        img = cv2.imread(item["path"])
        c = np.asarray(item["corners"], float)
        h, w = img.shape[:2]
        f = float(item.get("f", max(h, w)))
        return item["path"], img, c, apply_h(h_from_corners(c), LATTICE), np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    if isinstance(item, (tuple, list)) and isinstance(item[1], str):
        # ViewCrafter frame: (photo id, clip dir with labels.json + frame_XX.png, frame index, ...); labels = projected board plane
        iid, clip, k = int(item[0]), item[1], int(item[2])
        L = _CLIPS.get(clip) or _CLIPS.setdefault(clip, json.load(open(os.path.join(clip, "labels.json"))))
        img = cv2.imread(os.path.join(clip, f"frame_{k:02d}.png"))
        grid = np.array(L["frames"][k]["grid"], float)
        h, w = img.shape[:2]
        f = L["f"][0] * w / L["render_size_hw"][1]
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        return iid, img, np.array([grid[0, 0], grid[0, 8], grid[8, 8], grid[8, 0]]), grid.reshape(81, 2), K
    if isinstance(item, (tuple, list)):
        iid, e, az, d = int(item[0]), float(item[1]), float(item[2]), float(item[3])
        from views import homography_view

        img, c4, grid, _ = homography_view(load(iid), idx.corners[iid], iid, e, az, d)
        return iid, img, c4, grid.reshape(81, 2), idx.K(iid)
    iid = int(item)
    c = idx.corners[iid]
    return iid, load(iid), c, apply_h(h_from_corners(c), LATTICE), idx.K(iid)


class RealBoardDataset(Dataset):
    def __init__(self, idx, ids, train=True, seed=0):
        self.idx, self.ids, self.train, self.seed = idx, ids, train, seed

    def __len__(self):
        return len(self.ids)

    def __getitem__(self, k):
        rng = np.random.default_rng((self.seed, k, np.random.randint(1 << 30)) if self.train else (self.seed, k))
        iid, img, c4, lat, K = get_item(self.idx, self.ids[k])
        H, W = img.shape[:2]
        Kl, dist = sample_lens(rng, W, H, K) if (self.train and rng.random() < 0.4) else (K, np.zeros(5))
        A = letterbox_map(W, H, rng, self.train, *((-0.9, 0.2) if isinstance(self.ids[k], dict) else (-0.25, 0.45)))  # tight crops: also zoom OUT
        Ai = cv2.invertAffineTransform(A)
        if dist.any():
            gy, gx = np.mgrid[0:IN, 0:IN].astype(np.float64)
            q = np.stack([gx.ravel() + 0.5, gy.ravel() + 0.5, np.ones(IN * IN)], 0)
            p = (Ai @ q).T.reshape(-1, 1, 2)
            src = cv2.undistortPoints(p, Kl, dist, P=K).reshape(IN, IN, 2).astype(np.float32) - 0.5
            pad = rng.integers(0, 255, 3).tolist()
            out = cv2.remap(img, src[..., 0], src[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=pad)
        else:
            pad = rng.integers(0, 255, 3).tolist() if self.train else [114, 114, 114]
            out = cv2.warpAffine(img, A, (IN, IN), flags=cv2.INTER_AREA if A[0, 0] < 1 else cv2.INTER_LINEAR, borderValue=pad)
        g = lat
        if dist.any():
            g = distort_pts(g, K, Kl, dist)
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


def _nadir(c, K, quad):
    sys.path.insert(0, os.path.join(HERE, "stress"))
    from pose import nadir_canvas

    try:
        return nadir_canvas(c, K, quad)
    except Exception:  # degenerate pose: no lean information (far away -> upright = the plain crop)
        return np.array([320.0, 1e6, 40.0], np.float32)


class RealSquareDataset(Dataset):
    def __init__(self, idx, ids, train=True, seed=0, jitter_sq=0.05):
        self.idx, self.ids, self.train, self.seed, self.jit = idx, ids, train, seed, jitter_sq

    def __len__(self):
        return len(self.ids)

    def __getitem__(self, k):
        rng = np.random.default_rng((self.seed, k, np.random.randint(1 << 30)) if self.train else (self.seed, k))
        iid, img, c, _, K = get_item(self.idx, self.ids[k])
        H, W = img.shape[:2]
        Kl, dist = sample_lens(rng, W, H, K) if (self.train and rng.random() < 0.4) else (K, np.zeros(5))
        if dist.any():
            c = distort_pts(c, K, Kl, dist)
        quad, i = canonical_quad(c)
        c_nad = c  # corners before jitter (pose for the upright crop)
        if self.train:
            sq_px = np.linalg.norm(quad[1] - quad[0]) / 8
            sg = self.jit * (3.0 if rng.random() < 0.15 else 1.0)
            quad = quad + rng.normal(0, sg * sq_px, quad.shape)
        canvas = warp_canvas(img, quad, (Kl, dist) if dist.any() else None)
        nadir = _nadir(c_nad, Kl, quad)
        if self.train:
            canvas = photometric(canvas, rng, 0.8)
        perm = canvas_perm(i)
        y = np.asarray(self.ids[k]["y"]) if isinstance(self.ids[k], dict) else self.idx.labels[iid]
        typ = np.where(y == 0, 0, np.where(y <= 6, y, y - 6))
        side = np.where(y == 0, -1, np.where(y <= 6, 0, 1))
        lum = np.where(side == 0, 0.85, np.where(side == 1, 0.1, 0.0)).astype(np.float32)  # white pieces light, black dark
        x = torch.from_numpy(np.ascontiguousarray(canvas)).permute(2, 0, 1).float() / 255.0
        return {
            "x": (x - 0.5) / 0.25,
            "type": torch.from_numpy(typ[perm]),
            "side": torch.from_numpy(side[perm]),
            "lum": torch.from_numpy(lum[perm]),
            "occ": torch.zeros(64),
            "nadir": torch.from_numpy(nadir),
        }
