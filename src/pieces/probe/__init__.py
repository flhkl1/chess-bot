"""Wrist-probe API (issue #21). Import as `from pieces.probe import posteriors, uncertainty, plan_probes, fuse, plan_viewpoint` with src on the path.
posteriors(raw, calib) -> (64,13) calibrated; uncertainty(post) -> dict of (64,) arrays; plan_probes(post, budget, C, policy) -> squares; fuse(post_o, post_w, alpha, beta, prior) -> posterior.
Calibrators: results/pieces/probe/calib_models.json (val_T = in-distribution; fenit_Tbin = per-elevation regime calibrator). See RESULTS.md (2026-11-17 WRIST PROBE)."""
from .core import expected_gain, fuse, plan_probes, posteriors, uncertainty, wrist_confusion  # noqa: F401
from .viewpoint import plan_viewpoint  # noqa: F401
