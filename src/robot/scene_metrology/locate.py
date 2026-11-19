"""locate_pieces: where does every piece stand on its square? (periodic board check, issue #90 follow-up)

From the overhead and the diagonal image, the calibrations, the board model and the scene profile (heights and radii, measured at setup), estimate the
BASE CENTRE of every piece and its offset from the centre of its square. The estimate is analysis by synthesis: the piece's known turned profile is
projected into both views at the hypothesised base centre and matched to the piece silhouette (chamfer residuals), so the parallax of an oblique view
(the top of a king is not above its base) is part of the model, not a correction applied afterwards. Occluded rays are dropped, the Gauss-Newton sigma
is inflated by a floor measured in the sim bench, and a confidence summarises how much of the silhouette was usable.

    est = locate_pieces(images, cams, board, profile, position=chess.Board(), size=(W, H), corner_px=...)
    est["e2"] -> dict(dx_mm, dy_mm, sigma_mm, conf, off_centre, letter, colour)

Frame: robot-0 frame of board_geometry (mm); dx, dy along the robot-frame x, y axes (the board axes are nearly aligned with them; `files_dir` and
`ranks_dir` give the exact board axes, `dx_file_mm` / `dx_rank_mm` are the same offset projected on them)."""
from __future__ import annotations

import chess
import cv2
import numpy as np

from . import pieces as PC
from .board import corner_shifts
from .lathe import FastCam
from .segment import roi_mask, segment

OFF_CENTRE_MM = 3.0           # an offset above this (after the sigma test) is reported as off centre
SIGMA_FLOOR_MM = 1.2          # RMS error of the offset on the sim bench (metrology_locate_eval.py); replaced by the fitted floors when present


def profile_params(profile):
    """scene_profile -> {letter: (height mm, radius mm at the fixed node grid ZG)} (the knight is its envelope)."""
    out = {}
    for L, p in profile["pieces"].items():
        z = np.array([q[0] for q in p["profile"]]) * 1e3
        r = np.array([q[1] for q in p["profile"]]) * 1e3
        h = p["height"] * 1e3
        rn = np.interp(PC.ZG, np.r_[0.0, z, h], np.r_[r[0], r, r[-1]])
        out[L] = (float(h), np.clip(rn, PC.R_BOUNDS[0] + 0.1, PC.R_BOUNDS[1] - 0.1))
    return out


def _layers(images, fcs, bm, pcs, occupied):
    layers, sep = [], {}
    z0 = bm.top_surface_z_mm
    for v, im in images.items():
        sg = segment(im, fcs[v], bm, [dict(name=p.name, letter=p.letter, white=p.white, square=p.square) for p in pcs], occupied=occupied)
        sep[v] = sg["sep"]
        for col in "wb":
            if sg["sep"][col] < 0.9 or not any(p.white == (col == "w") for p in pcs):
                continue
            other = "b" if col == "w" else "w"
            care = sg["roi"] & ~cv2.dilate(sg["masks"][other].astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
            L = PC.Layer(fcs[v], col, sg["masks"][col].astype(np.float32), care.astype(np.float32))
            L.idx = [i for i, p in enumerate(pcs) if p.white == (col == "w")]
            L.view = v
            layers.append(L)
    return layers, sep


def locate_pieces(images, cams, board, profile, position=None, size=None, corner_px=None, sweeps=2, prior_sigma=15.0, floor_mm=SIGMA_FLOOR_MM,
                  off_centre_mm=OFF_CENTRE_MM, common_mode=True):
    """images {view: RGB}, cams {view: board_geometry.Camera (undistorted)}, board = BoardModel, profile = scene_profile dict, position = chess.Board
    (default: the start position), size = (W, H), corner_px {view: 4x2} (optional: the board finder's corners, used for the view's pixel offset).
    common_mode: subtract, per colour, the median offset of all pieces of that colour (calibration / mask-edge bias common to the pieces seen from the same side);
    valid while fewer than half of a colour's pieces are displaced (a periodic check, not a re-setup).
    -> {square: dict(dx_mm, dy_mm, sigma_mm, conf, off_centre, letter, colour, ...)}; plus the key "_meta"."""
    position = position or chess.Board()
    views = list(images)
    size = size or (images[views[0]].shape[1], images[views[0]].shape[0])
    fcs = {v: FastCam(cams[v], size) for v in views}
    pcs = []
    for sq, pc in position.piece_map().items():
        s = chess.square_name(sq)
        pcs.append(PC.Piece(name=s, letter=pc.symbol().upper(), white=pc.color, square=s, c0=np.array(board.square_center(s), float)))
    occupied = {p.square for p in pcs}
    layers, sep = _layers(images, fcs, board, pcs, occupied)
    if not layers:
        return {"_meta": dict(error="no separable colour class", sep=sep)}
    fit = PC.Fit(pcs, layers, board.top_surface_z_mm, square=board.square_mm)
    fit.use_head = False
    fit.self_cal = True
    for t, (h, r) in profile_params(profile).items():
        fit.params[t] = (h, r)
    if corner_px:
        for v, s_ in corner_shifts(board, cams, corner_px, size).items():
            if v in fit.shift:
                fit.shift[v] = np.array(s_, float)
    for it in range(sweeps):
        for i in range(len(pcs)):
            fit.fit_offsets(i, prior_sigma=prior_sigma, bound=14.0)
        if it == 0:
            fit.fit_shifts()
    fd = np.array(board.files_dir[:2], float)
    rd = np.array(board.ranks_dir[:2], float)
    cm = {}
    for col in (True, False):
        idx = [i for i, p in enumerate(pcs) if p.white == col]
        cm["w" if col else "b"] = np.median(fit.off[idx], axis=0) if (idx and common_mode) else np.zeros(2)
    out = {}
    for i, p in enumerate(pcs):
        c_ = cm["w" if p.white else "b"]
        dx, dy = float(fit.off[i, 0] - c_[0]), float(fit.off[i, 1] - c_[1])
        sg = fit.off_sigma.get(i)
        s_gn = float(np.hypot(*sg)) if sg else 5.0
        valid = fit.off_valid.get(i, 0.0)
        rms = fit.off_rms.get(i, 9.0)
        conf = float(np.clip(0.5 * valid + 0.5 * np.exp(-rms / 2.0), 0, 1))
        if p.letter == "N":
            conf *= 0.7                       # envelope model: the asymmetric head biases the silhouette
        sigma = float(np.hypot(s_gn, floor_mm / max(conf, 0.2)))
        mag = float(np.hypot(dx, dy))
        out[p.square] = dict(dx_mm=dx, dy_mm=dy, dx_file_mm=float(dx * fd[0] + dy * fd[1]), dx_rank_mm=float(dx * rd[0] + dy * rd[1]), sigma_mm=sigma, conf=conf,
                             off_centre=bool(mag > off_centre_mm and mag - 1.5 * sigma > 0.5), magnitude_mm=mag, letter=p.letter, colour="w" if p.white else "b",
                             valid_rays=valid, resid_px=rms)
    out["_meta"] = dict(common_mode_mm={k: v.tolist() for k, v in cm.items()}, sep=sep, shifts={v: s_.tolist() for v, s_ in fit.shift.items()}, off_centre_mm=off_centre_mm)
    return out
