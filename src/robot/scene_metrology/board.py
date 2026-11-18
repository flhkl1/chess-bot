"""Board metrology beyond the playing-area corners of #35: border (frame) width, board thickness, refined surface height.

The corners of the 8x8 playing area come from board_geometry.fit_board (two views). This module adds
  * border width: both camera images are rectified onto the board's top plane (z = surface height). Anything lying IN that plane
    (the frame's outer edge, an inlay line) shows up at the same plane position in both rectified images, anything at another
    height (table texture, shadows, the side wall) shifts differently in the two views. The frame ends at the first colour change
    beyond the squares that is plane-consistent (strong in both views) and does not revert to the frame colour (an inlay stripe does).
  * thickness: the side wall facing a camera. Along the image of the vertical through a point of the top outer edge the wall is a
    colour run between the top edge and the table; the run length through the projection of the vertical gives the thickness.
  * surface height: with the board lying on the table the thickness IS the surface height; fused with the (noisier) two-view z.
Needs numpy and cv2. Frame: mm, robot frame of board_geometry."""
from __future__ import annotations

import cv2
import numpy as np

from .lathe import FastCam

RES = 0.4            # mm per pixel of the rectified plane image
B_MAX = 80.0         # largest border searched (mm)


def _axes(bm):
    u = np.array(bm.files_dir, float)[:3]
    v = np.array(bm.ranks_dir, float)[:3]
    c = np.array(bm.center_mm, float)
    return c, u / np.linalg.norm(u), v / np.linalg.norm(v)


def rectify_strip(img, cam: FastCam, bm, side: int, S):
    """Rectified strip beside the board on the `side` (+1: +u i.e. the h-file side, -1: the a-file side), over ranks 3-6 (b in +-2S),
    d from 4S - 6 mm to 4S + B_MAX outward. Returns float32 (n_b, n_d, 3) RGB samples (rows = lateral b, columns = d)."""
    c, u, v = _axes(bm)
    d = np.arange(4 * S - 6.0, 4 * S + B_MAX, RES)
    b = np.arange(-2 * S, 2 * S, RES)
    D, B = np.meshgrid(d, b)
    P = c[None, None, :] + side * D[..., None] * u[None, None, :] + B[..., None] * v[None, None, :]
    px, z = cam.project(P.reshape(-1, 3))
    mx = px[:, 0].reshape(D.shape).astype(np.float32)
    my = px[:, 1].reshape(D.shape).astype(np.float32)
    out = cv2.remap(cv2.GaussianBlur(img, (0, 0), 0.8), mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return out.astype(np.float32), d - 4 * S


def _lab(rgb):
    return cv2.cvtColor(np.clip(rgb, 0, 255).astype(np.uint8)[None], cv2.COLOR_RGB2LAB)[0].astype(np.float32)


def border_from_side(imgs, cams, bm, side):
    """-> dict(border_mm, strength, candidates) for one side, or border_mm None."""
    S = bm.square_mm
    prof = []
    for v, im in imgs.items():
        strip, dd = rectify_strip(im, cams[v], bm, side, S)
        lab = _lab(np.median(strip, axis=0))                       # robust to pieces leaning over the strip: median over the lateral extent
        prof.append(lab)
    dd = np.asarray(dd)
    k = int(round(1.5 / RES))
    e = []
    for lab in prof:
        g = np.zeros(len(dd))
        g[k:-k] = np.linalg.norm(lab[2 * k:] - lab[:-2 * k], axis=1)
        e.append(cv2.GaussianBlur(g[None].astype(np.float32), (0, 0), 0.8 / RES)[0])
    c = np.minimum(e[0], e[1]) if len(e) > 1 else e[0]               # plane-consistent: both views must show the edge
    # candidates: local maxima of c beyond 2.5 mm
    cand = [i for i in range(k + 1, len(dd) - k - 1) if dd[i] > 4.5 and c[i] >= c[i - 1] and c[i] > c[i + 1] and c[i] > 4.0]
    cand = [i for i in cand if c[i] > 0.25 * c.max()]
    frame_lab = [np.median(lab[(dd > 2.8) & (dd < 4.2)], axis=0) for lab in prof]
    for i in cand:
        ok = True
        for lab, fl in zip(prof, frame_lab):
            beyond = np.median(lab[(dd > dd[i] + 2.0) & (dd < dd[i] + 7.0)], axis=0) if np.any((dd > dd[i] + 2.0) & (dd < dd[i] + 7.0)) else lab[-1]
            if np.linalg.norm(beyond - fl) < 8.0:               # reverts to the frame colour: an inlay stripe, not the frame's end
                ok = False
        if ok:
            return dict(border_mm=float(dd[i]), strength=float(c[i]), candidates=[float(dd[j]) for j in cand])
    return dict(border_mm=None, strength=float(c.max()), candidates=[float(dd[j]) for j in cand])


def measure_border(images, cams, bm, size):
    fcs = {v: FastCam(cams[v], size) for v in images}
    res = [border_from_side(images, fcs, bm, s) for s in (-1, +1)]
    vals = [r["border_mm"] for r in res if r["border_mm"] is not None]
    if not vals:
        return dict(border_mm=None, sigma_mm=25.0, per_side=res)
    b = float(np.median(vals)) if len(vals) == 2 and abs(vals[0] - vals[1]) < 6 else float(min(vals))
    sig = 1.0 + 0.5 * (abs(vals[0] - vals[1]) if len(vals) == 2 else 6.0)
    return dict(border_mm=b, sigma_mm=sig, per_side=res)


def _scan(lab, q0, dr, s):
    pts = q0[None, :] + s[:, None] * dr[None, :]
    H, W = lab.shape[:2]
    if not np.all((pts[:, 0] > 1) & (pts[:, 0] < W - 2) & (pts[:, 1] > 1) & (pts[:, 1] < H - 2)):
        return None
    return cv2.remap(lab, pts[:, 0].astype(np.float32)[None], pts[:, 1].astype(np.float32)[None], cv2.INTER_LINEAR)[0]


def _cross(dist, s, level, start):
    j = np.flatnonzero(dist[start:] > level)
    if len(j) == 0:
        return None
    k = start + j[0]
    if k == 0:
        return float(s[0])
    return float(s[k - 1] + (s[k] - s[k - 1]) * (level - dist[k - 1]) / max(dist[k] - dist[k - 1], 1e-6))


def measure_thickness(images, cams, bm, size, border_mm, table_z=0.0):
    """Board thickness from the wall that faces a camera. Along the image of the vertical through a point of the top outer edge the
    colour runs board top -> wall -> table. The half-way points of the two colour steps are two image points; the lower one is
    back-projected to the table plane, the upper one to the vertical wall plane through it: its height is the thickness. Independent of
    the border estimate (it only places the scan) and of the two-view plane height."""
    S = bm.square_mm
    c, u, v = _axes(bm)
    ests = []
    for name, im in images.items():
        cam = FastCam(cams[name], size)
        lab = cv2.cvtColor(cv2.GaussianBlur(im, (0, 0), 0.8), cv2.COLOR_RGB2LAB).astype(np.float32)
        half = 4 * S + border_mm
        for n_out, lat in ((u, v), (-u, v), (v, u), (-v, u)):
            mid = c + n_out * half
            if np.dot(cam.centre - mid, n_out) <= 20.0:
                continue
            for lt in (-1.5 * S, -0.5 * S, 0.5 * S, 1.5 * S):
                E = mid + lat * lt
                p0, _ = cam.project(E[None])
                p1, _ = cam.project((E - np.array([0, 0, 10.0]))[None])
                dr = p1[0] - p0[0]
                if np.linalg.norm(dr) < 1.5:
                    continue
                dr = dr / np.linalg.norm(dr)
                s = np.arange(-40.0, 100.0, 0.25)
                col = _scan(lab, p0[0], dr, s)
                if col is None:
                    continue
                ctop = np.median(col[(s > -30) & (s < -12)], axis=0)
                dtop = cv2.GaussianBlur(np.linalg.norm(col - ctop, axis=1)[None].astype(np.float32), (0, 0), 3.0)[0]
                i0 = _cross(dtop, s, 8.0, int(np.searchsorted(s, -8.0)))
                if i0 is None:
                    continue
                wall = np.median(col[(s > i0 + 6) & (s < i0 + 10)], axis=0)
                Dw = float(np.linalg.norm(wall - ctop))
                if Dw < 20.0:
                    continue
                sa = _cross(dtop, s, 0.5 * Dw, int(np.searchsorted(s, i0 - 6)))
                dw = cv2.GaussianBlur(np.linalg.norm(col - wall, axis=1)[None].astype(np.float32), (0, 0), 3.0)[0]
                plate = float(np.median(dw[s > 70]))
                if plate < 20.0 or sa is None:
                    continue
                sb = _cross(dw, s, 0.5 * plate, int(np.searchsorted(s, i0 + 8)))
                if sb is None:
                    continue
                db = cam.ray_dir(p0[0] + sb * dr)
                dt = cam.ray_dir(p0[0] + sa * dr)
                lam = (table_z - cam.centre[2]) / db[2]
                B = cam.centre + lam * db
                den = np.dot(n_out, dt)
                if abs(den) < 1e-6:
                    continue
                mu = np.dot(n_out, B - cam.centre) / den
                ests.append(float((cam.centre + mu * dt)[2] - table_z))
    if not ests:
        return dict(thickness_mm=None, sigma_mm=15.0, n=0)
    e = np.array(ests)
    med = float(np.median(e))
    mad = float(1.4826 * np.median(np.abs(e - med)))
    return dict(thickness_mm=med, sigma_mm=float(max(0.7, mad / np.sqrt(max(len(e) / 2, 1)))), n=len(e), spread_mm=mad)


def refine_board(images, cams, corner_px, size):
    """Playing-area fit (#35) + thickness + border, iterated once so the plane height used for rectification is the measured one.
    Returns (BoardModel with border_mm / thickness_mm / z set, info dict with sigmas)."""
    from board_geometry import fit_board
    views = list(images)
    bm0 = fit_board([(cams[v], corner_px[v]) for v in views], z_prior_mm=10.0)
    th = measure_thickness(images, cams, bm0, size, 25.0)
    if th["thickness_mm"] is not None:
        bm = fit_board([(cams[v], corner_px[v]) for v in views], z_prior_mm=th["thickness_mm"], z_sigma_mm=0.1)           # the wall measurement is independent of the camera pose errors that make the corner-only z drift: hard prior
    else:
        bm = bm0
    br = measure_border(images, cams, bm, size)
    th = measure_thickness(images, cams, bm, size, br["border_mm"] if br["border_mm"] is not None else 25.0) if br["border_mm"] is not None else th
    bm.border_mm = br["border_mm"]
    bm.thickness_mm = th["thickness_mm"]
    info = dict(thickness=th, border=br, z_two_view_mm=bm0.top_surface_z_mm)
    return bm, info
