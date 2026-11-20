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


def _fcams(cams, size, views, shifts=None):
    out = {}
    for v in views:
        f = FastCam(cams[v], size)
        if shifts and v in shifts:                              # view-specific pixel offset between where the board model projects and where the corners were seen
            f.cx += shifts[v][0]
            f.cy += shifts[v][1]
        out[v] = f
    return out


def measure_border(images, cams, bm, size, shifts=None):
    fcs = _fcams(cams, size, images, shifts)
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


def _dark_strip_edges(col, s, max_px=120.0):
    """Edges (s_top, s_base) of a wall that is DARKER than both the board top and the table (black / dark-stained wall seen between a bright frame and the table,
    also when it is only a few pixels wide): half-way crossings of the lightness on both sides of the lightness minimum. None if no such strip."""
    L = cv2.GaussianBlur(col[:, 0][None].astype(np.float32), (0, 0), 2.0)[0]
    m = (s > -6) & (s < max_px)
    if not m.any():
        return None
    im = int(np.flatnonzero(m)[np.argmin(L[m])])
    lmin = float(L[im])
    lf = float(np.median(col[(s > -30) & (s < -12), 0]))
    t = (s > s[im] + 10) & (s < s[im] + 25)
    if not t.any():
        return None
    lt = float(np.median(col[t, 0]))
    if not (lmin < 0.5 * min(lf, lt) and lf - lmin > 25 and lt - lmin > 25):
        return None
    lo, hi = 0.5 * (lf + lmin), 0.5 * (lmin + lt)
    k = im
    while k > 0 and L[k] < lo:
        k -= 1
    if k == 0:
        return None
    den = L[k + 1] - L[k]
    sa = float(s[k] + (s[k + 1] - s[k]) * (lo - L[k]) / (den if abs(den) > 1e-6 else -1e-6))
    k = im
    while k < len(s) - 1 and L[k] < hi:
        k += 1
    if k == len(s) - 1:
        return None
    sb = float(s[k - 1] + (s[k] - s[k - 1]) * (hi - L[k - 1]) / max(L[k] - L[k - 1], 1e-6))
    # the wall's step is sharp, the contact shadow and the frame's bevel are soft: snap each half-level crossing to the steepest point of the lightness within +-3 px
    g = np.gradient(L, s)
    for name in ("sa", "sb"):
        c0 = sa if name == "sa" else sb
        w = (s > c0 - 3.0) & (s < c0 + 3.0)
        if w.any():
            j = np.flatnonzero(w)[np.argmax(np.abs(g[w]))]
            if name == "sa":
                sa = float(s[j])
            else:
                sb = float(s[j])
    return (sa, sb) if sb - sa >= 1.5 else None


def _cross(dist, s, level, start):
    j = np.flatnonzero(dist[start:] > level)
    if len(j) == 0:
        return None
    k = start + j[0]
    if k == 0:
        return float(s[0])
    return float(s[k - 1] + (s[k] - s[k - 1]) * (level - dist[k - 1]) / max(dist[k] - dist[k - 1], 1e-6))


def measure_thickness(images, cams, bm, size, border_mm, table_z=0.0, shifts=None):
    """Board thickness from the wall that faces a camera. Along the image of the vertical through a point of the top outer edge the
    colour runs board top -> wall -> table. The half-way points of the two colour steps are two image points; the lower one is
    back-projected to the table plane, the upper one to the vertical wall plane through it: its height is the thickness. Independent of
    the border estimate (it only places the scan) and of the two-view plane height."""
    S = bm.square_mm
    c, u, v = _axes(bm)
    ests, bws, strips, views_of = [], [], [], []
    fcs = _fcams(cams, size, images, shifts)
    for name, im in images.items():
        cam = fcs[name]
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
                edges = _dark_strip_edges(col, s)
                used_strip = edges is not None
                if edges is not None:
                    sa, sb = edges
                else:
                    sa = sb = None
                ctop = np.median(col[(s > -30) & (s < -12)], axis=0)
                if sa is None:
                    dtop = cv2.GaussianBlur(np.linalg.norm(col - ctop, axis=1)[None].astype(np.float32), (0, 0), 3.0)[0]
                    i0 = _cross(dtop, s, 8.0, int(np.searchsorted(s, -8.0)))
                    if i0 is None:
                        continue
                    wsel = (s > i0 + 6) & (s < i0 + 10)
                    if not wsel.any():                      # empty strip range (strip too short): skip it, do not take the median of nothing (NaN + numpy warnings)
                        continue
                    wall = np.median(col[wsel], axis=0)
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
                strips.append(used_strip)
                views_of.append(name)
                bws.append(float(np.dot(n_out, B - c) - 4 * S))              # the wall is vertical: its base point on the table IS the board's outer edge
    if not ests:
        return dict(thickness_mm=None, sigma_mm=15.0, n=0)
    e = np.array(ests)
    med = float(np.median(e))
    mad = float(1.4826 * np.median(np.abs(e - med)))
    bw = np.array(bws)
    bmed = float(np.median(bw))
    bmad = float(1.4826 * np.median(np.abs(bw - bmed)))
    return dict(thickness_mm=med, sigma_mm=float(max(0.7, mad / np.sqrt(max(len(e) / 2, 1)))), n=len(e), spread_mm=mad, border_wall_mm=bmed, border_wall_spread_mm=bmad, strip_frac=float(np.mean(strips)),
                per_view={v: dict(median=float(np.median([x for x, w in zip(e, views_of) if w == v])), n=int(sum(1 for w in views_of if w == v))) for v in set(views_of)})


def corner_shifts(bm, cams, corner_px, size):
    """Per view: mean (observed - predicted) pixel offset of the 4 corners of the fitted board. Under a small calibration error each view sees
    the board where its own (slightly wrong) camera does not project it; this offset is the first estimate of the view's self-calibration shift."""
    out = {}
    X = np.array([bm.corners_mm[k] for k in ("a1", "h1", "h8", "a8")], float)
    for v in cams:
        if corner_px.get(v) is None:
            continue
        f = FastCam(cams[v], size)
        p, _ = f.project(X)
        out[v] = (np.asarray(corner_px[v], float) - p).mean(0)
    return out


def _plausible(th, z_two_view, tol=8.0):
    """A thickness more than `tol` mm away from the corner-only height is not a measurement (the wall has the table's colour: glossy veneer board on an
    oak table, a wall in shadow): drop it instead of letting it drag the plane."""
    if th["thickness_mm"] is not None and abs(th["thickness_mm"] - z_two_view) > tol:
        return dict(thickness_mm=None, sigma_mm=15.0, n=th.get("n", 0), rejected_mm=th["thickness_mm"])
    return th


def _reliable(th, z_two_view=None):
    """>= 4 scans within 1 mm of each other, and (when given) consistent with the corner-only two-view height to 5 mm: a wrong but consistent edge
    (black wall on a black frame) must not become a hard prior."""
    ok = th["thickness_mm"] is not None and th["n"] >= 4 and th.get("spread_mm", 9.0) < 3.0
    tol = 8.0 if th.get("strip_frac", 0.0) >= 0.6 else 5.0           # a dark wall strip between a bright frame and the table is specific; the generic colour step is not
    return bool(ok and (z_two_view is None or abs(th["thickness_mm"] - z_two_view) < tol))


def board_consistency(thickness, z_two_view, z_final, border_wall, border_frame, plane_from_bases=None):
    """Do the independent height / border witnesses agree? Witnesses of the board-top height: the wall step (thickness), the corner-fit plane of the two
    views (`z_two_view`, 2.7 mm median / 5 mm p95 error alone), the piece bases (`plane_from_bases`, a diagnostic of the full piece fit), the per-view wall
    estimates; of the border: the wall base and the frame edge. A consistent-but-wrong wall (black wall on a black frame: 17.3 mm thick for 10 mm, border
    +18 mm, spread 0.1 mm) must not pass: hard disagreements -> 'board_geometry_uncertain' with the candidate range and a fallback.
    Hard: |thickness - corner z| > 7.5; wall vs frame border > 4 mm unless the specific dark-strip cue AND the corner z both back the wall; piece
    bases vs the used height > 4. Soft (two needed): the two views' wall heights differ > 6 mm, only the generic colour-step cue, thickness vs corner z > 4.5.
    -> dict(status, reasons, z_candidates_mm, fallback)."""
    th = thickness or {}
    t = th.get("thickness_mm")
    hard, soft = [], []
    cands = {"corner_fit": z_two_view}
    if t is not None:
        cands["wall_thickness"] = t
    if plane_from_bases is not None:
        cands["piece_bases"] = plane_from_bases
    dt = None if t is None else abs(t - z_two_view)
    strip = th.get("strip_frac", 0.0)
    if dt is not None and dt > 7.5:
        hard.append(f"wall thickness {t:.1f} mm vs corner-fit height {z_two_view:.1f} mm")
    if border_wall is not None and border_frame is not None and abs(border_wall - border_frame) > 4.0:
        if not (strip >= 0.6 and dt is not None and dt <= 4.5):
            hard.append(f"wall-base border {border_wall:.1f} mm vs frame-edge border {border_frame:.1f} mm")
    if plane_from_bases is not None and abs(plane_from_bases - z_final) > 4.0:
        hard.append(f"piece bases put the board top at {plane_from_bases:.1f} mm, used {z_final:.1f} mm")
    pv = th.get("per_view") or {}
    if len(pv) >= 2 and all(v["n"] >= 3 for v in pv.values()):
        m = [v["median"] for v in pv.values()]
        if max(m) - min(m) > 6.0:
            soft.append(f"views disagree on the wall height ({min(m):.1f} vs {max(m):.1f} mm)")
    if t is not None and strip < 0.3:
        soft.append("only the generic colour-step cue (no dark wall strip)")
    if dt is not None and dt > 4.5:
        soft.append(f"thickness differs from the corner-fit height by {dt:.1f} mm")
    ok = not hard and len(soft) < 2
    v = [x for x in cands.values() if x is not None]
    return dict(status="ok" if ok else "board_geometry_uncertain", reasons=hard + soft, z_candidates_mm=cands,
                fallback=None if ok else dict(top_z_mm=float(z_two_view), z_range_mm=[float(min(v)), float(max(v))], thickness_mm=None,
                                              border_mm=None if border_wall is None and border_frame is None else float(min(x for x in (border_wall, border_frame) if x is not None)),
                                              action="wrist look at the board edge, or ask the user to confirm the board height; until then plan on the corner-fit height (it does not depend on the wall's colour: 2.7 mm median error) with the candidate range as its sigma, and the smaller border"))


def refine_board(images, cams, corner_px, size):
    """Playing-area fit (#35) + thickness + border, iterated so that the plane height used for rectification is the measured one and each
    view's corner offset is accounted for. Returns (BoardModel with border_mm / thickness_mm / z set, info dict with sigmas and view shifts)."""
    from board_geometry import fit_board
    views = list(images)
    views_px = [(cams[v], corner_px[v]) for v in views]
    bm0 = fit_board(views_px, z_prior_mm=10.0)
    th = measure_thickness(images, cams, bm0, size, 25.0, shifts=corner_shifts(bm0, cams, corner_px, size))
    th = _plausible(th, bm0.top_surface_z_mm)
    # first pass: a soft prior from the rough thickness; second pass (border known): the wall measurement is independent of the pose errors that
    # make the corner-only z drift, so when it is consistent (>= 4 scans within 1 mm) it becomes a nearly hard prior
    bm = fit_board(views_px, z_prior_mm=th["thickness_mm"], z_sigma_mm=(0.01 if _reliable(th, bm0.top_surface_z_mm) else 1.0)) if th["thickness_mm"] is not None else bm0
    sh = corner_shifts(bm, cams, corner_px, size)
    br = measure_border(images, cams, bm, size, sh)
    th2 = _plausible(measure_thickness(images, cams, bm, size, br["border_mm"] if br["border_mm"] is not None else 25.0, shifts=sh), bm0.top_surface_z_mm)
    if _reliable(th2, bm0.top_surface_z_mm):
        th = th2
        bm = fit_board(views_px, z_prior_mm=th["thickness_mm"], z_sigma_mm=0.01)
        sh = corner_shifts(bm, cams, corner_px, size)
        br = measure_border(images, cams, bm, size, sh)
    elif th2["thickness_mm"] is not None and (th["thickness_mm"] is None or th2.get("spread_mm", 9) < th.get("spread_mm", 9)):
        th = th2
    br_frame = dict(br)
    if th.get("border_wall_mm") is not None and _reliable(th, bm0.top_surface_z_mm) and th["n"] >= 4 and th.get("border_wall_spread_mm", 9.0) < 3.0 and 0.0 <= th["border_wall_mm"] <= 90.0:
        # the wall base on the table plane is the outer edge, whatever the frame looks like (printed coordinates, inlays, a table-coloured frame)
        br = dict(br, border_mm=float(th["border_wall_mm"]), sigma_mm=float(max(1.0, th["border_wall_spread_mm"] / np.sqrt(th["n"] / 2))), source="wall base")
    bm.border_mm = br["border_mm"]
    bm.thickness_mm = th["thickness_mm"]
    th["reliable"] = bool(_reliable(th, bm0.top_surface_z_mm))
    cons = board_consistency(th, bm0.top_surface_z_mm, bm.top_surface_z_mm, th.get("border_wall_mm"), br_frame.get("border_mm"))
    info = dict(consistency=cons, thickness=th, border=br, border_frame=br_frame, z_two_view_mm=bm0.top_surface_z_mm, shifts={v: s_.tolist() for v, s_ in sh.items()})
    return bm, info
