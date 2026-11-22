"""Walk-up board reader interface (percep-model, PR #173). Real data only; no legality or game-state priors.

Conventions (shared with dataset/README.md)
  square index r*8+f, a1=0, h1=7, a8=56; classes 0=empty, 1..6=P N B R Q K, 7..12=p n b r q k.
  Geometry units are SQUARE UNITS: board frame has a1 CORNER at (0,0), x along the files (a->h), y along the ranks (1->8),
  the board spans [0,8]x[0,8]; callers scale by square_mm from calib/board_model.json. H maps board (x,y,1) -> undistorted
  image px; R,t map board-frame points (x,y,0 in square units, z up) into the camera frame, t in square units.
  The reader undistorts raw frames itself with calib/camera_intrinsics_<camera>.json.

read_view(image_bgr, camera, corners=None) -> ViewRead
  probs[64,13]    temperature-scaled posterior (T fitted on held-out real data disjoint by video/session from the test set)
  visible[64]     False = cell outside the image or flagged occluded (arm); probs row is UNIFORM there, never NaN
  board_pose      dict(ok, H, R, t, corners_px, score, source in {"given","found"})
  orientation     None when corners are given (a1 fixed by calibration). When found: orientation_scores[4] and
                  orientation_probs[4] and reads[4] (probs for each of the 4 rotations of the corner order); a rotated board
                  reads confidently but every square is wrong, so callers must not trust reads[0] blindly.
  board_conf      calibrated P(all 64 squares exactly right) = the gate quantity (risk curve per lighting stratum in the report)

read_views(views) fuses SYNCHRONISED views of one static board (owned here; percep-probe owns planning/geometry and may pass
per-square view weights w[v,64] in (0,1], 1 = full weight):
  p_fused(sq) ∝ prior * prod_v ( p_v(sq) / prior )^(tau_v * w_v(sq))
The class prior (training prior, ~50% empty) is divided out of every view before multiplying, otherwise N views count it N times.
tau (<=1) tempers each likelihood ratio because views of one square share lighting and appearance and are not independent;
tau is fitted, and fused board_conf calibration is checked, on real synchronised overhead/side/wrist frames (release data-20261121).
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class ViewRead:
    probs: np.ndarray            # [64,13]
    visible: np.ndarray          # [64] bool
    board_pose: dict
    board_conf: float
    orientation: dict | None = None
    info: dict = field(default_factory=dict)


def fuse(prob_views, prior, tau=1.0, weights=None, eps=1e-9):
    """prob_views [V,64,13] posteriors (uniform rows for invisible squares), prior [13], tau scalar or [V],
    weights [V,64] or None. Returns fused [64,13], rows sum to 1. A uniform row carries no information only if
    its weight is zero or it is exactly the prior: callers pass invisible squares with weight 0."""
    P = np.asarray(prob_views, float)
    prior = np.asarray(prior, float)
    V = P.shape[0]
    tau = np.broadcast_to(np.asarray(tau, float), (V,))
    w = np.ones((V, 64)) if weights is None else np.asarray(weights, float)
    logp = np.log(prior + eps)[None, :].repeat(64, 0)
    for v in range(V):
        logp = logp + (tau[v] * w[v])[:, None] * (np.log(P[v] + eps) - np.log(prior + eps)[None, :])
    logp -= logp.max(1, keepdims=True)
    q = np.exp(logp)
    return q / q.sum(1, keepdims=True)
