"""Wrist-camera close-up of a critical piece (king, queen, rook): extra silhouette layers for the joint fit.

The wrist camera is calibrated relative to the TCP (src/robot/wrist_cam.py) so a close side look gives a metric silhouette of one piece at
~5-10x the pixels per mm of the overhead view. Here: view scoring (which arm pose sees the piece's full height from the side at a useful
distance), and the conversion of a wrist image + pose into a Layer for pieces.Fit. The arm poses themselves come from the IK / view planner
(sim: ik_chess/scripts/metrology_sim.py render_wrist_views). The pose error of the real rig (no hand-eye calibration yet, wrist_cam.py)
is passed in as the camera used for the fit."""
from __future__ import annotations

import cv2
import numpy as np

from . import pieces as PC
from .lathe import FastCam
from .segment import segment


def view_score(cam: FastCam, c_xy, z0, h_prior=100.0, r_prior=22.0, max_elev_deg=60.0):
    """Higher is better; -inf if the piece's base and top points are not both inside the image with a margin or the camera looks down too steeply."""
    W, H = cam.size
    P = np.array([[c_xy[0], c_xy[1], z0 + 2.0], [c_xy[0], c_xy[1], z0 + h_prior]])
    px, z = cam.project(P)
    if (z < 40).any():
        return -np.inf
    m = 0.08
    if not (np.all(px[:, 0] > m * W) and np.all(px[:, 0] < (1 - m) * W) and np.all(px[:, 1] > m * H) and np.all(px[:, 1] < (1 - m) * H)):
        return -np.inf
    el = cam.elevation_deg(np.array([c_xy[0], c_xy[1], z0 + 0.5 * h_prior]))
    if el > max_elev_deg or el < -10:
        return -np.inf
    if abs(cam.R[2, 0]) > np.sin(np.deg2rad(12.0)):          # image roll: the side look must keep the vertical vertical
        return -np.inf
    dist = float(np.linalg.norm(cam.centre - np.array([c_xy[0], c_xy[1], z0 + 0.5 * h_prior])))
    if not 110.0 <= dist <= 300.0:
        return -np.inf
    span = abs(px[1, 1] - px[0, 1]) / H                    # fraction of the image height the piece spans
    return float(span - 0.01 * abs(el - 12.0))


def wrist_layer(image, cam: FastCam, bm, pieces, target_idx, neighbour_idx=()):
    """Layer for one wrist image of pieces[target_idx]; neighbours that may share the image are drawn (not fitted)."""
    p = pieces[target_idx]
    sg = segment(image, cam, bm, [dict(name=p.name, letter=p.letter, white=p.white, square=p.square)])
    col = "w" if p.white else "b"
    other = "b" if col == "w" else "w"
    care = sg["roi"] & ~cv2.dilate(sg["masks"][other].astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    L = PC.Layer(cam, col, sg["masks"][col].astype(np.float32), care.astype(np.float32))
    L.idx = [target_idx] + list(neighbour_idx)
    L.targets = [target_idx]
    L.view = "wrist_" + p.square
    return L, sg
