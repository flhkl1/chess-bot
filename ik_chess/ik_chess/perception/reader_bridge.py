"""Bridge to percep-model's reader (src/pieces/reader2/read_view.py, PR #173): ONE fusion implementation, theirs.

* `reader_module()` loads read_view from $READER_VIEW when set, else from src/pieces/reader2 in THIS checkout (never a forked copy, never read from a git branch); it raises FileNotFoundError when neither exists.
* `ReaderBridge(read_views=None)` is the object ProbeSession wants: `.read_views(views)` -> namespace(probs (64,13), board_conf). It calls the module's `read_views` (images in, the
  trained reader). Until that is wired to a model it raises NotImplementedError and the bridge raises `ReaderNotReady` (never a silent fallback to made-up reads).
* `ModelledReader` reads from PRE-COMPUTED per-view probabilities (the sim's modelled sensor, or a test): views are (probs[64,13], camera, w[64]) and the fusion is the module's own `fuse`
  (tau per camera, prior divided out once per view). It is how the planner is exercised end to end before the model exists, with the same fusion code the real reader will use.
Wrist views carry `board_pose = dict(ok, R, t, source='given')`, camera<-board in SQUARE units (capture.pose_cam_from_board), as read_view's pose-driven wrist mode expects."""
from __future__ import annotations

import importlib.util
import logging
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
_MOD = None
LOG = logging.getLogger("perception.reader")


class ReaderNotReady(RuntimeError):
    pass


def reader_module():
    global _MOD
    if _MOD is not None:
        return _MOD
    for p in (os.environ.get("READER_VIEW"), ROOT / "src" / "pieces" / "reader2" / "read_view.py"):
        if p and Path(p).exists():
            spec = importlib.util.spec_from_file_location("read_view", p)
            m = importlib.util.module_from_spec(spec)
            sys.modules["read_view"] = m                 # dataclasses look the defining module up in sys.modules
            spec.loader.exec_module(m)
            _MOD = m
            return _MOD
    raise FileNotFoundError(f"read_view.py not found: set READER_VIEW or use a checkout that contains src/pieces/reader2 (looked in {ROOT / 'src' / 'pieces' / 'reader2'})")


def wrist_pose_arg(R, t):
    return dict(ok=True, R=np.asarray(R, float).tolist(), t=np.asarray(t, float).tolist(), source="given")


class ReaderBridge:
    def __init__(self, read_views=None):
        self._rv = read_views

    def read_views(self, views):
        fn = self._rv or reader_module().read_views
        try:
            out = fn(views)
        except NotImplementedError as e:
            raise ReaderNotReady("percep-model's read_views is not wired to a trained model yet (PR #173); use ModelledReader for planner tests") from e
        probs = np.asarray(getattr(out, "probs", out[0] if isinstance(out, tuple) else out), float)
        bc = getattr(out, "board_conf", None)
        warns = list(getattr(out, "warnings", None) or [])  # e.g. 'view too steep / reading not trusted: ...' (reader2/view_warnings.py): every one goes to the runner log
        for w in warns:
            LOG.warning("%s", w)
        return SimpleNamespace(probs=probs, board_conf=None if bc is None else float(bc), warnings=warns)


class ModelledReader:
    """views: (probs[64,13], camera, w[64] or None, optional pose). Fused with read_view.fuse (the shared implementation)."""

    def __init__(self, tau=0.7, prior=None):
        self.tau = tau
        self.prior = prior

    def read_views(self, views):
        m = reader_module()
        prior = np.full(13, 1 / 13) if self.prior is None else np.asarray(self.prior, float)
        P = np.stack([np.asarray(v[0], float) for v in views])
        w = np.stack([np.ones(64) if len(v) < 3 or v[2] is None else np.asarray(v[2], float) for v in views])
        taus = self.tau if np.ndim(self.tau) == 0 else np.array([self.tau[v[1]] for v in views])
        return SimpleNamespace(probs=m.fuse(P, prior, taus, w), board_conf=None)


def fuse_update(P_prev, R, w, tau, prior=None):
    """One more view folded into a fused belief with the shared fuse(): P_prev enters as a full-weight view (its own prior factor cancels), R at tau*w."""
    m = reader_module()
    prior = np.full(13, 1 / 13) if prior is None else np.asarray(prior, float)
    return m.fuse(np.stack([np.asarray(P_prev, float), np.asarray(R, float)]), prior, np.array([1.0, tau]), np.stack([np.ones(64), np.asarray(w, float)]))
