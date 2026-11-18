"""End-to-end on-scene estimate from what the robot has: two images, two calibrations, the board corner pixels, the start FEN.

    prof = estimate_scene(images, cams, corner_px, size)           # colour segmentation (the real path)
    prof = estimate_scene(..., oracle_masks=...)                   # diagnostic: perfect piece masks (sim only)
"""
from __future__ import annotations

import time

import chess
import cv2
import numpy as np

from board_geometry import fit_board

from . import pieces as PC
from .lathe import FastCam
from .segment import segment

NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}


def start_pieces(board_model, fen_board=None):
    fb = fen_board or chess.Board()
    out = []
    for sq, pc in fb.piece_map().items():
        s = chess.square_name(sq)
        out.append(PC.Piece(name=s, letter=pc.symbol().upper(), white=pc.color, square=s, c0=np.array(board_model.square_center(s), float)))
    return out


def estimate_scene(images, cams, corner_px, size, oracle_masks=None, z_prior=None, verbose=False, outer=3, board_model=None,
                   sep_min=0.9, fen_board=None):
    """images / cams / corner_px: dict view -> RGB image / board_geometry.Camera (estimated calibration) / 4x2 corner pixels.
    oracle_masks: optional dict (view, square) -> bool mask. Returns dict with board model, per-type fits and diagnostics."""
    t0 = time.time()
    views = list(images)
    binfo = None
    if board_model is not None:
        bm = board_model
    elif z_prior is not None:
        bm = fit_board([(cams[v], corner_px[v]) for v in views], z_prior_mm=z_prior)
    else:
        from .board import refine_board
        bm, binfo = refine_board(images, cams, corner_px, size)
    fcs = {v: FastCam(cams[v], size) for v in views}
    pcs = start_pieces(bm, fen_board)
    z0 = bm.top_surface_z_mm
    info = dict(board=bm, sep={}, views=views, board_info=binfo)
    layers = []
    seg = {}
    for v in views:
        if oracle_masks is None:
            seg[v] = segment(images[v], fcs[v], bm, [dict(name=p.name, letter=p.letter, white=p.white, square=p.square) for p in pcs])
            info["sep"][v] = seg[v]["sep"]
            masks, roi = seg[v]["masks"], seg[v]["roi"]
        else:
            masks = {c: np.zeros(size[::-1], bool) for c in "wb"}
            for p in pcs:
                masks["w" if p.white else "b"] |= oracle_masks[(v, p.square)]
            from .segment import roi_mask
            roi = roi_mask(fcs[v], [p.c0 for p in pcs], z0)
            info["sep"][v] = {"w": 1.0, "b": 1.0}
        for col in "wb":
            if info["sep"][v][col] < sep_min:
                continue
            other = "b" if col == "w" else "w"
            care = roi & ~cv2.dilate(masks[other].astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
            L = PC.Layer(fcs[v], col, masks[col].astype(np.float32), care.astype(np.float32))
            L.idx = [i for i, p in enumerate(pcs) if p.white == (col == "w")]
            L.view = v
            layers.append(L)
        info.setdefault("masks", {})[v] = masks
    if not layers:
        info["error"] = "no separable colour class"
        return info
    # ---- baseline A / B heights and the initial heights for the fit
    hA = {t: {v: [] for v in views} for t in PC.LETTERS}
    for L in layers:
        for i in L.idx:
            p = pcs[i]
            h = PC.axis_top_height(L.obs, L.cam, p.c0[:2], z0)
            if h is not None:
                hA[p.letter][L.view].append((h, L.cam.elevation_deg(np.r_[p.c0[:2], z0 + 0.5 * h])))
    info["A"], info["B"], h_init = {}, {}, {}
    for t in PC.LETTERS:
        per = {}
        for v in views:
            if hA[t][v]:
                per[v] = (float(np.median([a for a, _ in hA[t][v]])), float(np.median([e for _, e in hA[t][v]])), len(hA[t][v]))
        info["A"][t] = per
        if len(views) >= 2 and all(v in per for v in views[:2]):
            b = PC.two_view_height(per[views[0]][0], per[views[0]][1], per[views[1]][0], per[views[1]][1])
            info["B"][t] = None if b is None else dict(h=float(b[0]), r_cap=float(b[1]))
        h_init[t] = float(np.clip(np.median([a[0] for a in per.values()]) * 0.97, 25, 130)) if per else 55.0
    fit = PC.Fit(pcs, layers, z0, square=bm.square_mm)
    fit.run(h_init, outer=outer, verbose=verbose)
    info["fit"] = fit
    info["params"] = {t: (fit.params[t][0], fit.params[t][1].copy()) for t in fit.params}
    info["offsets"] = fit.off.copy()
    info["pieces"] = pcs
    info["time_s"] = time.time() - t0
    return info
