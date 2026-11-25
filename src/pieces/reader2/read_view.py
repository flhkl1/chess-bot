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

Addendum 2026-11-22 (percep-probe requests, approved by main)
  * read_views([(image, camera, w[64] in 0..1), ...], boards=None): ONE fusion implementation, owned here. The per-view tempering
    exponent tau_cam is multiplied by w per square (w=0 -> no information). w is the probe's geometry prediction (in frame, expected
    occlusion by neighbours under current beliefs, px per square, elevation); `visible` stays the reader's own verdict and is
    combined as w_eff = w * visible. tau_cam is fitted here per camera on synchronised real frames.
  * read_view(image, 'wrist', board_pose=given): pose-driven mode, R,t in SQUARE UNITS (a1 corner at 0,0, x files, y ranks, z up),
    camera<-board. No board finding (a wrist frame sees ~2x2..4x4 squares, never four corners). Squares whose cell is outside the
    frame get uniform rows and visible=False. Hand-eye error is ~2.8 mm (~6.4 px, ~10% of a square): crops are cut with PADDING
    (>= 0.25 square each side) and the reader is trained with matching jitter so the padding is calibrated, not just hoped for.
  * PRIOR: probs ARE posteriors that contain the class prior of the training set. The vector is published as READER_PRIOR
    (read_view.PRIOR, 13 floats, ~0.50 empty) and stored next to the checkpoint; read_views divides it out once per extra view.
  * Tail calibration reported per camera and per elevation bin (<45, 45-60, >=60 deg) and wrist range 5-15 cm: P(correct | p>0.99)
    per square, and board-level: of fused boards with board_conf>=0.99 the fraction exactly right, with Clopper-Pearson bounds.
  * Evaluation includes illegal and arbitrary boards (no kings, nine queens, pawns on the back rank, one-colour boards, empty
    board). The reader has NO colour-count, king-count or legality prior: the new head is a direct per-square 13-class softmax, not
    the old 2-means side clustering (which ASSUMES two sides are present: a one-colour board always gets some pieces labelled
    as the other side). Both are measured below in the baseline, as the reason for the change.

Surface addendum (agreed with the board-surface agent, PR #201 into nov21-int)
  read_view(image, camera, corners=None, board_pose=None, surface=None); read_views takes `surface` the same way. surface=None is the
  flat default and must stay bit-identical (regression test required before merge). `surface` is a plain-numpy object in the READER
  frame (square units, a1 corner at (0,0), x files, y ranks, z up the base-plane normal): z(xy), normal(xy), sigma_z(xy), xy (N,2)
  with a square centre at (f+0.5, r+0.5); built by ik_chess BoardSurface.to_reader_frame(). The reader projects each square footprint
  (corners + centre at z, piece top at z + piece height) through the camera model, widens crop padding by sigma_z, and sets visible=False
  for squares behind a ridge. board_pose gains (additions only): surface {given, z_centres[64], normals[64,3], source},
  flatness_residual_px / flatness_residual_sq (RMS and max reprojection error of the 81 grid points under the best single homography;
  > ~0.15 square flags a warped board and triggers surface estimation), and, for the bundle adjustment run by the surface agent:
  lattice_px (81,2) detected grid-corner pixels in the undistorted image (NaN where not detected) with lattice_conf (81,), and
  camera_pose {K, dist, R, t} (camera<-board, square units; None without intrinsics). A surface exists only after calibration; in
  walk-up mode the flatness residual is the trigger. No robustness claim for warped boards without a real labelled capture.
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
    warnings: list = field(default_factory=list)  # plain user-facing sentences (view_warnings.py): 'view too steep / reading not trusted: ...'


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


PRIOR = np.array([0.5] + [0.5 / 12] * 12)  # placeholder until the real training prior is stored with the checkpoint


def read_views(views, boards=None, prior=PRIOR, tau=None, surface=None):
    """views: list of (image, camera, w[64]) or (image, camera, w, board_pose). Not wired to a model yet (PR #173 in progress);
    the fusion maths is `fuse`."""
    raise NotImplementedError("reader model not trained yet; see PR #173")
