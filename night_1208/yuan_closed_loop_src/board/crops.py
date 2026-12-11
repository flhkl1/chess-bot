"""Top-down warp and 64 per-square crops from a board->image homography."""

import cv2
import numpy as np
from geometry import SQUARE_NAMES


def topdown(img, H, px_per_sq=48, margin_sq=0.5):
    """Warp so that rank 8 is at the top and file a at the left. Returns (warped, T) where T maps board
    squares -> warped pixels."""
    S, m = px_per_sq, margin_sq
    size = int(round((8 + 2 * m) * S))
    # board (x,y) -> warped (u,v): u = (x+m)*S, v = (8 - y + m)*S
    T = np.array([[S, 0, m * S], [0, -S, (8 + m) * S], [0, 0, 1]], np.float64)
    M = T @ np.linalg.inv(H)  # image -> warped
    return cv2.warpPerspective(img, M, (size, size), flags=cv2.INTER_LINEAR), T


def square_crops(img, H, px_per_sq=48, pad=0.15, up=0.0):
    """Returns (crops[64, h, w, C], names[64]) in index order r*8+f (a1, b1, ..., h8).
    pad: context around each square (fraction of a square). up: extra room toward the top of the warp
    (rank-8 side) for tall pieces seen by a tilted camera."""
    m = pad + up + 0.05
    warped, _ = topdown(img, H, px_per_sq, m)
    S = px_per_sq
    cw = int(round((1 + 2 * pad) * S))
    ch = int(round((1 + 2 * pad + up) * S))
    out = []
    for idx in range(64):
        r, f = divmod(idx, 8)
        x0 = int(round((f + m - pad) * S))
        y0 = int(round((7 - r + m - pad - up) * S))
        out.append(warped[y0 : y0 + ch, x0 : x0 + cw])
    return np.stack(out), list(SQUARE_NAMES)


def contact_sheet(crops, names=None, cols=8):
    """8x8 grid image of crops in board layout (rank 8 on top), for eyeballing."""
    h, w = crops.shape[1:3]
    sheet = np.zeros((8 * h, 8 * w) + crops.shape[3:], crops.dtype)
    for idx in range(64):
        r, f = divmod(idx, 8)
        sheet[(7 - r) * h : (8 - r) * h, f * w : (f + 1) * w] = crops[idx]
    return sheet
