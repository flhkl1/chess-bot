# ruff: noqa: SIM115
"""Test-time multi-scale / multi-view BoardNet detection: the image is letterboxed at several zoom levels (and horizontally flipped); every
candidate board is refined with refine.py; the candidate with most RANSAC inliers (>= 25, rms <= 0.06 sq) wins. Still fully automatic."""

import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from infer import board_probs, fit_board, to_input
from refine import checker_score, quad_ok, refine


def candidates(net, im, zooms=(1.0, 0.75, 1.4, 1.9), flips=(False, True)):
    out = []
    H, W = im.shape[:2]
    for z in zooms:
        for fl in flips:
            S = 512
            s = S / max(H, W) * z
            A = np.array([[s, 0, S / 2 - s * W / 2], [0, s, S / 2 - s * H / 2]])
            src = im[:, ::-1] if fl else im
            lb = cv2.warpAffine(src, A, (S, S), flags=cv2.INTER_AREA if s < 1 else cv2.INTER_LINEAR, borderValue=(114, 114, 114))
            d = fit_board(board_probs(net, to_input(lb)[None])[0], A)
            if not d["ok"]:
                continue
            c = np.asarray(d["corners"], float)
            if fl:
                c = c.copy()
                c[:, 0] = W - c[:, 0]
                c = c[::-1].copy()  # mirror reverses the cyclic order
            out.append((c, d["n_matched"]))
    return out


def best(net, im, use_checker=False):
    """Returns (refined quad or None, info) choosing the candidate with most refine inliers."""
    best_q, best_info, best_n = None, {"accepted": False, "inliers": 0}, -9
    for c, nm in candidates(net, im):
        if not quad_ok(c, im.shape):
            continue
        q, info = refine(im, c)
        if not info.get("accepted"):
            continue
        sc = checker_score(im, q)
        key = sc + 0.01 * info["inliers"]
        if (sc >= 0.5 or not use_checker) and key > best_n:
            best_q, best_info, best_n = q, {**info, "n_matched": nm, "checker": sc}, key
    return best_q, best_info
