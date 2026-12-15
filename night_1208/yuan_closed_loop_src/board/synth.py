"""Synthetic chessboard renderer with a physical camera model.

The camera is fixed over a table. The board moves on the table: translation (tx, ty) in mm and yaw.
Pieces are drawn as projected cylinders so they occlude grid corners the way real pieces do.
Use it to test detection under true board motion, with exact ground truth.
"""

import cv2
import numpy as np
from geometry import OUTER

START_FEN_RANKS = ["rnbqkbnr", "pppppppp", "8", "8", "8", "8", "PPPPPPPP", "RNBQKBNR"]  # rank 8 -> 1


def start_occupancy():
    occ = {}
    for i, row in enumerate(START_FEN_RANKS):
        r = 7 - i
        f = 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                occ[(f, r)] = ch
                f += 1
    return occ


def random_occupancy(rng, n):
    cells = rng.choice(64, size=n, replace=False)
    pieces = "PNBRQKpnbrqk"
    return {(int(c) % 8, int(c) // 8): pieces[rng.integers(12)] for c in cells}


class Camera:
    def __init__(self, w=640, h=480, f=520.0, height_mm=650.0, back_mm=150.0, look_at=(0.0, 0.0)):
        """Pinhole camera at (0, -back, height) in table frame (mm), looking at look_at on the table.
        back_mm=0 gives a straight top-down overhead view, and larger values tilt it."""
        self.w, self.h = w, h
        self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], np.float64)
        C = np.array([0.0, -back_mm, height_mm])
        target = np.array([look_at[0], look_at[1], 0.0])
        z = target - C
        z /= np.linalg.norm(z)
        up_hint = np.array([0.0, 1.0, 0.0])  # table +y appears toward image top
        x = np.cross(z, up_hint)
        if np.linalg.norm(x) < 1e-6:
            x = np.array([1.0, 0, 0])
        x /= np.linalg.norm(x)
        # image x should follow table +x; flip if needed
        if x[0] < 0:
            x = -x
        y = np.cross(z, x)
        self.R = np.stack([x, y, z])  # world -> cam rotation (rows = cam axes)
        self.t = -self.R @ C

    def project(self, P):
        P = np.asarray(P, np.float64).reshape(-1, 3)
        Pc = P @ self.R.T + self.t
        uv = Pc[:, :2] / Pc[:, 2:3]
        return uv @ self.K[:2, :2].T + self.K[:2, 2]


def board_to_table(xy_sq, sq_mm, tx, ty, yaw_deg):
    """Board coords (squares) -> table coords (mm, z=0). The board center (4,4) sits at (tx, ty)."""
    xy = (np.asarray(xy_sq, np.float64).reshape(-1, 2) - 4.0) * sq_mm
    a = np.deg2rad(yaw_deg)
    Rz = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    out = xy @ Rz.T + [tx, ty]
    return np.hstack([out, np.zeros((len(out), 1))])


def render(
    rng,
    cam=None,
    sq_mm=35.0,
    tx=0.0,
    ty=0.0,
    yaw=0.0,
    occupancy=None,
    border_sq=0.6,
    piece_h_mm=45.0,
    noise=4.0,
    blur=True,
):
    """Returns image (BGR uint8), gt dict with outer corners (a1,h1,h8,a8 px), H (board->img)."""
    cam = cam or Camera()
    occupancy = occupancy or {}
    W, Hh = cam.w, cam.h

    # background: smooth random texture plus a table-ish tint
    bg = rng.integers(60, 200, size=(Hh // 16 + 1, W // 16 + 1, 3)).astype(np.uint8)
    bg = cv2.resize(bg, (W, Hh), interpolation=cv2.INTER_CUBIC)
    bg = cv2.GaussianBlur(bg, (0, 0), 6)
    img = bg.copy()

    def P(xy_sq, z=0.0):
        pts = board_to_table(xy_sq, sq_mm, tx, ty, yaw)
        pts[:, 2] = z
        return cam.project(pts)

    light = np.array(rng.integers(185, 235, 3))
    dark = np.array(rng.integers(50, 120, 3))
    frame = np.array(rng.integers(20, 80, 3))
    # board texture, top-down, S px per square, rank 8 at the top
    S, b = 64, border_sq
    T = int(round((8 + 2 * b) * S))
    tex = np.empty((T, T, 3), np.uint8)
    tex[:] = frame
    for r in range(8):
        for f in range(8):
            col = dark if (f + r) % 2 == 0 else light
            x0 = int(round((f + b) * S))
            y0 = int(round((7 - r + b) * S))
            tex[y0 : y0 + S, x0 : x0 + S] = col
    # board (x,y) -> texture (OpenCV pixel-centre coords)
    A = np.array([[S, 0, b * S - 0.5], [0, -S, (8 + b) * S - 0.5], [0, 0, 1]], np.float64)
    Hb = cv2.getPerspectiveTransform(OUTER.astype(np.float32), P(OUTER).astype(np.float32))
    # render at SS x then area-downsample: hi-res coords p2 = SS*p + (SS-1)/2
    SS = 3
    U = np.array([[SS, 0, (SS - 1) / 2], [0, SS, (SS - 1) / 2], [0, 0, 1]], np.float64)
    M = U @ Hb @ np.linalg.inv(A)
    big = cv2.resize(img, (W * SS, Hh * SS), interpolation=cv2.INTER_LINEAR)
    mask = cv2.warpPerspective(
        np.full(tex.shape[:2], 255, np.uint8), M, (W * SS, Hh * SS), flags=cv2.INTER_LINEAR
    )
    warped = cv2.warpPerspective(tex, M, (W * SS, Hh * SS), flags=cv2.INTER_LINEAR)
    a = (mask.astype(np.float32) / 255)[..., None]
    big = (warped * a + big * (1 - a)).astype(np.uint8)
    img = cv2.resize(big, (W, Hh), interpolation=cv2.INTER_AREA)

    # pieces: cylinders, drawn far-to-near (by camera depth)
    items = []
    for (f, r), ch in occupancy.items():
        c = board_to_table([[f + 0.5, r + 0.5]], sq_mm, tx, ty, yaw)[0]
        depth = (cam.R @ c + cam.t)[2]
        items.append((depth, f, r, ch))
    for _depth, f, r, ch in sorted(items, reverse=True):
        rad = 0.33 * sq_mm
        h = piece_h_mm * (1.0 if ch.lower() in "kq" else 0.8 if ch.lower() in "rbn" else 0.6)
        th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        c = board_to_table([[f + 0.5, r + 0.5]], sq_mm, tx, ty, yaw)[0]
        ring = np.stack([c[0] + rad * np.cos(th), c[1] + rad * np.sin(th), np.zeros_like(th)], 1)
        top = ring.copy()
        top[:, 2] = h
        pts = np.vstack([cam.project(ring), cam.project(top)]).astype(np.float32)
        hull = cv2.convexHull(pts)
        col = (230, 225, 215) if ch.isupper() else (35, 30, 30)
        col = tuple(int(np.clip(v + rng.integers(-15, 16), 0, 255)) for v in col)
        cv2.fillConvexPoly(img, np.round(hull * 16).astype(np.int32), col, lineType=cv2.LINE_AA, shift=4)
        cv2.polylines(
            img,
            [np.round(cam.project(top) * 16).astype(np.int32)],
            True,
            tuple(min(255, v + 25) for v in col),
            1,
            cv2.LINE_AA,
            shift=4,
        )

    # lighting gradient, blur, noise
    gy, gx = np.mgrid[0:Hh, 0:W].astype(np.float32)
    g = 1.0 + 0.25 * ((gx / W - 0.5) * rng.uniform(-1, 1) + (gy / Hh - 0.5) * rng.uniform(-1, 1))
    img = img.astype(np.float32) * g[..., None]
    if blur:
        img = cv2.GaussianBlur(img, (0, 0), rng.uniform(0.4, 1.0))
    img += rng.normal(0, noise, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)

    corners = P(OUTER)
    H = cv2.getPerspectiveTransform(OUTER.astype(np.float32), corners.astype(np.float32))
    return img, {
        "corners": corners,
        "H": H,
        "tx": tx,
        "ty": ty,
        "yaw": yaw,
        "sq_mm": sq_mm,
        "occupancy": occupancy,
    }
