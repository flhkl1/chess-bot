"""Set-adaptation measurement code (cb-9r03): label swap, scorer, impossible-configuration score, fallback mass, and the in-context model's structural
properties (no square index: permuting the query squares permutes the output; per-square variant: one query square cannot see another)."""
import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "pieces", "setadapt"))
import audit  # noqa: E402
import gt_overlay  # noqa: E402
import methods as M  # noqa: E402

START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR"


def test_fen_to_labels_start_position():
    y = np.array(gt_overlay.fen_to_labels(START))
    assert y.shape == (64,) and y[0] == 4 and y[4] == 6 and y[60] == 12 and (y[8:16] == 1).all() and (y[48:56] == 7).all() and (y[16:48] == 0).all()


def test_swap_colour_involution_keeps_empty_and_hidden():
    y = np.array([0, 1, 6, 7, 12, -1])
    s = M.swap_colour(y)
    assert s.tolist() == [0, 7, 12, 1, 6, -1]
    assert (M.swap_colour(s) == y).all()
    assert torch.equal(M.swap_colour(torch.tensor(y)), torch.tensor(s))


def test_board_stats_counts_colour_only_and_exact():
    y = np.array(gt_overlay.fen_to_labels(START))
    assert M.board_stats(y.copy(), y)["exact"]
    p = y.copy()
    p[0] = 10  # white rook read as black rook: type right, colour wrong
    st = M.board_stats(p, y)
    assert st["colour_only"] == 1 and not st["exact"] and st["piece_ok"] == st["occ"] - 1


def test_impossible_score():
    y = np.array(gt_overlay.fen_to_labels(START))
    assert audit.impossible(y) == 0
    z = y.copy(); z[3] = 1  # white pawn on rank 1 replacing the queen: rank violation + a ninth pawn
    assert audit.impossible(z) == 2
    z = y.copy(); z[4] = 0  # white king missing
    assert audit.impossible(z) == 1


def test_with_fallback_is_a_distribution_and_keeps_absent_classes_possible():
    rng = np.random.default_rng(0)
    pb = M.softmax(rng.normal(size=(64, 13)))
    pm = np.zeros((64, 13)); pm[:, :5] = 0.2  # support lacks classes 5..12
    out = M.with_fallback(pm, set(range(5)), pb)
    assert np.allclose(out.sum(1), 1.0) and (out[:, 5:] > 0).all()


def test_icl_has_no_square_index_and_persquare_isolates_queries():
    torch.manual_seed(0)
    hs, hq = torch.randn(1, 64, 512), torch.randn(1, 64, 512)
    ys = torch.randint(0, 13, (1, 64))
    perm = torch.randperm(64)
    for per in (False, True):
        net = M.ICL(d=32, layers=1, heads=4, persquare=per).eval()
        with torch.no_grad():
            a = net(hs, ys, hq)
            b = net(hs, ys, hq[:, perm])
        assert torch.allclose(a[:, perm], b, atol=1e-4)  # permutation equivariant: no square-position prior
        if per:
            hq2 = hq.clone(); hq2[:, 10] = torch.randn(512)
            with torch.no_grad():
                c = net(hs, ys, hq2)
            assert torch.allclose(a[:, [i for i in range(64) if i != 10]], c[:, [i for i in range(64) if i != 10]], atol=1e-4)
