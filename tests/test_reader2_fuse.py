import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "reader2"))
from read_view import fuse

PRIOR = np.array([0.5] + [0.5 / 12] * 12)


def test_single_view_is_identity():
    p = np.random.default_rng(0).dirichlet(np.ones(13), 64)[None]
    assert np.allclose(fuse(p, PRIOR), p[0], atol=1e-6)


def test_prior_not_double_counted():
    # a view that says exactly the prior carries no information: fusing it changes nothing
    p = np.random.default_rng(1).dirichlet(np.ones(13), 64)
    f = fuse(np.stack([p, np.tile(PRIOR, (64, 1))]), PRIOR)
    assert np.allclose(f, p, atol=1e-6)


def test_agreeing_views_sharpen_and_weight_zero_ignores():
    p = np.full((64, 13), 0.02)
    p[:, 3] = 1 - 0.02 * 12
    f2 = fuse(np.stack([p, p]), PRIOR)
    assert (f2[:, 3] > p[:, 3]).all()
    bad = np.roll(p, 1, 1)
    w = np.array([np.ones(64), np.zeros(64)])
    assert np.allclose(fuse(np.stack([p, bad]), PRIOR, weights=w), p, atol=1e-6)
