import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "pieces" / "reader2"))
import orientation as OR

FIT = json.load(open(ROOT / "results" / "pieces" / "reader2" / "orientation_fit_13class.json"))
W = np.array(FIT["weights_parity_layout"])
W_GEO = FIT["weight_parity_geometry_only"]


def test_haarlem_is_confident_in_at_most_one_rotation():
    fx = json.load(open(ROOT / "results" / "pieces" / "reader2" / "novelty_haarlem_fixture.json"))
    bc = np.array([r["board_conf"] for r in fx["reads"]])
    pred = np.array([r["pred"] for r in fx["reads"]])
    gray = np.array([r["gray"] for r in fx["reads"]])
    assert (bc >= 0.9).sum() >= 2  # board_conf alone is confident in several different rotations (the bug)
    F = OR.features(gray, pred)
    # DEFAULT configuration (parity + rank layout; layout ON since 2026-11-24): confident in exactly one rotation
    p = OR.orientation_probs(F, W)  # default: layout ON
    oc, best = OR.oriented_conf(bc, pred, p)
    assert (oc >= 0.9).sum() == 1 and abs(p.sum() - 1) < 1e-9
    # geometry-only configuration (layout OFF): the 0/180 degree tie is reported honestly, nothing reaches 0.9
    pg = OR.orientation_probs(F, W_GEO, use_layout=False)
    ocg, _ = OR.oriented_conf(bc, pred, pg)
    top2 = np.argsort(-pg)[:2]
    assert (ocg >= 0.9).sum() == 0 and abs(pg[top2[0]] - pg[top2[1]]) < 0.1 and (top2[0] - top2[1]) % 4 == 2 and pg[top2].sum() > 0.95


def test_identical_reads_share_orientation_mass():
    pred = np.zeros((4, 64), int)  # an empty board reads the same in every rotation
    oc, _ = OR.oriented_conf(np.full(4, 0.97), pred, np.array([0.4, 0.3, 0.2, 0.1]))
    assert np.allclose(oc, 0.97)


def test_parity_and_layout_features():
    gray = np.where(OR.DARK, 40.0, 200.0)  # a1 dark: light squares brighter
    pred = np.zeros(64, int)
    assert OR.parity_feature(gray, pred) > 0.5
    assert OR.parity_feature(np.where(OR.DARK, 200.0, 40.0), pred) < -0.5
    lay = np.zeros(64, int)
    lay[8:16], lay[48:56] = 1, 7  # white pawns on rank 2, black on rank 7
    assert OR.layout_feature(lay) > 0.5 and OR.layout_feature(np.where(lay == 1, 7, np.where(lay == 7, 1, 0))) < -0.5
