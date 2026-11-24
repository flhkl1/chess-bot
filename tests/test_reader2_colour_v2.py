import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "reader2"))
import colour_v2 as V


def _synth_feats(path, n=300, seed=0):
    rng = np.random.default_rng(seed)
    D, T, S, W, B = [], [], [], [], []
    for b in range(n):
        k = rng.integers(6, 20)
        w = (rng.random(k) < 0.5).astype(int)
        if w.all() or not w.any():
            w[0], w[1] = 1, 0
        hue = rng.uniform(0, 2 * np.pi, 2)
        base = np.where(w == 1, rng.uniform(55, 80), rng.uniform(10, 35))
        d = np.stack([base + rng.normal(0, 4, k), 40 * np.cos(hue[w]) + rng.normal(0, 4, k), 40 * np.sin(hue[w]) + rng.normal(0, 4, k)], 1)
        D.append(d); T.append(rng.integers(1, 7, k)); S.append(rng.choice(64, k, replace=False)); W.append(w); B.append(np.full(k, b))
    np.savez(path, desc=np.concatenate(D), typ=np.concatenate(T), sq=np.concatenate(S), white=np.concatenate(W), board=np.concatenate(B), src=np.array(["s"] * n), ids=np.array([str(i) for i in range(n)]))


def test_recolour_keeps_white_lighter_and_changes_hue():
    rng = np.random.default_rng(0)
    d = np.stack([np.r_[np.full(5, 70.0), np.full(5, 20.0)], np.r_[np.full(5, 3.0), np.full(5, 3.0)], np.zeros(10)], 1)
    w = np.r_[np.ones(5, int), np.zeros(5, int)]
    for _ in range(50):
        o = V.recolour(d, w, rng)
        assert o[w == 1, 0].mean() > o[w == 0, 0].mean()
    assert np.abs(V.recolour(d, w, rng)[:, 1:] - d[:, 1:]).max() > 1.0


def test_tokens_are_board_relative():
    d = np.array([[50.0, 5, 5], [20, 5, 5], [80, 5, 5]])
    t1 = V.tokens(d, np.array([1, 2, 6]), np.array([0, 9, 63]))
    t2 = V.tokens(d + np.array([10.0, 0, 0]), np.array([1, 2, 6]), np.array([0, 9, 63]))
    assert np.allclose(t1, t2, atol=1e-5)  # a global brightness shift does not change the tokens


def test_model_learns_relative_colour(tmp_path):
    _synth_feats(tmp_path / "tr.npz", 300, 0)
    _synth_feats(tmp_path / "va.npz", 80, 1)
    best = V.train(str(tmp_path / "tr.npz"), str(tmp_path / "va.npz"), str(tmp_path / "m.pt"), epochs=8)
    assert best > 0.93
