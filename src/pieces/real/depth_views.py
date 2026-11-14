# ruff: noqa: SIM115
"""Depth-reprojection novel views of a real photo, anchored to the known board plane (run in the tripo venv: torch + transformers).

  data/pieces/tripo/venv/bin/python src/pieces/real/depth_views.py
Depth Anything V2 Small (Apache-2.0, 24.8M parameters) gives relative inverse depth. It is fitted (robust affine in inverse depth)
to the exact depth of the board plane, known from the labelled corners and the focal estimate, so pieces get depth relative to the
plane. Pixels inside the board quad use the plane depth unless the monocular depth says they are clearly in front (pieces). The
cloud is re-projected into the requested camera with a z-buffer (3x3 splats) and the holes are inpainted (OpenCV Telea).
Labels are the board plane projected through the requested camera (exact if the geometry is right; checked by overlay).
"""

import os
import sys

import cv2
import numpy as np
import torch
from PIL import Image
from transformers import pipeline

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]
from views import ANG, LATTICE, apply_h, cam_pose, h_from_corners, new_view_params, plane_h, source_cam

_PIPE = None


def depth_model():
    global _PIPE
    if _PIPE is None:
        _PIPE = pipeline("depth-estimation", model="depth-anything/Depth-Anything-V2-Small-hf", device=0)
    return _PIPE


def anchored_depth(img_bgr, corners, iid):
    """Per-pixel camera-z depth (units: squares) of the photo, anchored to the board plane. Returns z, K, R, t."""
    S = img_bgr.shape[0]
    f = ANG[iid]["f"] * 0.5
    K = np.array([[f, 0, S / 2], [0, f, S / 2], [0, 0, 1.0]])
    R, t = source_cam(iid, corners, f, S)  # x_cam = R X_board + t
    pd = depth_model()(Image.fromarray(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)))["predicted_depth"]
    disp = pd.squeeze().cpu().numpy() if hasattr(pd, "cpu") else np.asarray(pd)
    disp = cv2.resize(disp.astype(np.float32), (S, S), interpolation=cv2.INTER_LINEAR)
    ys, xs = np.mgrid[0:S, 0:S].astype(np.float64)
    ray = np.stack([(xs - S / 2) / f, (ys - S / 2) / f, np.ones_like(xs)], -1)  # camera rays with z = 1
    n = R[:, 2]
    z_plane = (n @ t) / (ray @ n)  # depth of the board plane along each ray (negative / huge where the ray misses it)
    quad = np.zeros((S, S), np.uint8)
    cv2.fillPoly(quad, [np.round(corners).astype(np.int32)], 1)
    inner = cv2.erode(quad, np.ones((25, 25), np.uint8)).astype(bool)
    ok = inner & (z_plane > 0) & np.isfinite(z_plane)
    # robust fit disp = a / z_plane + b on board pixels (pieces are outliers)
    x = (1.0 / z_plane[ok])[::7]
    y = disp[ok][::7]
    a, b = np.polyfit(x, y, 1)
    for _ in range(4):
        r = np.abs(y - (a * x + b))
        keep = r < 2.0 * np.median(r) + 1e-6
        a, b = np.polyfit(x[keep], y[keep], 1)
    inv = (disp - b) / a  # = 1 / z (anchored)
    z_mono = np.where(inv > 1e-4, 1.0 / np.maximum(inv, 1e-4), 1e4)
    zp = np.where(z_plane > 0, z_plane, 1e4)
    z = np.where(quad.astype(bool), np.where(z_mono < 0.94 * zp, z_mono, zp), z_mono)  # plane inside the board unless in front of it
    z = np.clip(z, 0.5 * z.min(), 5 * np.median(z))
    on_plane = quad.astype(bool) & ~(z_mono < 0.94 * zp) & (z_plane > 0)
    if a <= 0 or on_plane.sum() < 0.6 * quad.sum():  # depth fit failed on this photo: treat the whole board quad as the plane
        on_plane = quad.astype(bool) & (z_plane > 0)
        z = np.where(on_plane, zp, z)
    return z, K, R, t, ray, on_plane


def depth_view(img, corners, iid, elev, az, dist_sq, cache=None):
    """Returns (view_bgr, grid(9,9,2)) for the requested camera. cache: dict reused across views of the same photo."""
    S = img.shape[0]
    if cache is None or "z" not in cache:
        z, K, R, t, ray, on_plane = anchored_depth(img, corners, iid)
        pts_cam = ray * z[..., None]
        Xb = (pts_cam.reshape(-1, 3) - t) @ R  # board coordinates (approximately orthonormal R)
        # board-plane pixels: use the exact inverse homography of the labelled corners so they match the labels exactly
        Hinv = np.linalg.inv(h_from_corners(corners))
        ys, xs = np.nonzero(on_plane)
        uvw = (Hinv @ np.stack([xs + 0.0, ys + 0.0, np.ones(len(xs))])).T
        Xb3 = Xb.reshape(S, S, 3)
        Xb3[ys, xs] = np.c_[uvw[:, :2] / uvw[:, 2:], np.zeros(len(xs))]
        Xb = Xb3.reshape(-1, 3)
        if cache is not None:
            cache.update(z=z, K=K, R=R, t=t, Xb=Xb)
    else:
        K, Xb = cache["K"], cache["Xb"]
    Rn, C = cam_pose(elev, az, dist_sq)
    Xn = (Xb - C) @ Rn.T
    zz = Xn[:, 2]
    uv = Xn[:, :2] / np.maximum(zz[:, None], 1e-6) * K[0, 0] + S / 2
    col = img.reshape(-1, 3)
    zbuf = np.full((S, S), np.inf, np.float32)
    ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
    valid = (zz > 0.1) & (ui >= 1) & (ui < S - 1) & (vi >= 1) & (vi < S - 1)
    ui, vi, zv, cv = ui[valid], vi[valid], zz[valid].astype(np.float32), col[valid]
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            np.minimum.at(zbuf, (vi + dy, ui + dx), zv)
    out = np.zeros((S, S, 3), np.uint8)
    filled = np.zeros((S, S), bool)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            sel = zv <= zbuf[vi + dy, ui + dx] * 1.01 + 1e-3
            out[vi[sel] + dy, ui[sel] + dx] = cv[sel]
            filled[vi[sel] + dy, ui[sel] + dx] = True
    holes = (~filled).astype(np.uint8) * 255
    holes = cv2.dilate(holes, np.ones((3, 3), np.uint8))
    inp = cv2.inpaint(out, holes, 5, cv2.INPAINT_TELEA)
    f = K[0, 0]
    Hn = plane_h(np.array([[f, 0, S / 2], [0, f, S / 2], [0, 0, 1.0]]), Rn, C)
    return inp, apply_h(Hn, LATTICE).reshape(9, 9, 2), float(1 - filled.mean())


if __name__ == "__main__":
    sys.path[:0] = [os.path.join(HERE, "..")]
    from data_real import RealIndex
    from view_sheet import VIEWS, overlay

    idx = RealIndex()
    ids = idx.split("train")[::144][:6]
    rows = []
    for iid in ids:
        img = cv2.imread(f"data/pieces/real/img1536/{iid}.jpg")
        c = idx.corners[iid]
        cache = {}
        tiles = []
        for kind, delta, name in VIEWS:
            e, az, d = new_view_params(iid, kind, delta)
            v, grid, hole = depth_view(img, c, iid, e, az, d, cache)
            tiles.append(overlay(v, grid, idx.labels[iid], f"{name} holes {100 * hole:.0f}%"))
        rows.append(np.hstack([cv2.resize(t, (480, 480)) for t in tiles]))
    os.makedirs("results/pieces/real/views", exist_ok=True)
    cv2.imwrite("results/pieces/real/views/sheet_depth.jpg", np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])
    print("ok", ids)
