import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "pieces" / "reader2"))
import orientation as OR

W = np.array(json.load(open(ROOT / "results" / "pieces" / "reader2" / "orientation_fit_13class.json"))["weights_parity_layout"])


def test_haarlem_is_confident_in_at_most_one_rotation():
    fx = json.load(open(ROOT / "results" / "pieces" / "reader2" / "novelty_haarlem_fixture.json"))
    bc = np.array([r["board_conf"] for r in fx["reads"]])
    pred = np.array([r["pred"] for r in fx["reads"]])
    gray = np.array([r["gray"] for r in fx["reads"]])
    assert (bc >= 0.9).sum() >= 2  # board_conf alone is confident in several different rotations (the bug)
    p = OR.orientation_probs(OR.features(gray, pred), W)
    oc, best = OR.oriented_conf(bc, pred, p)
    assert (oc >= 0.9).sum() <= 1 and abs(p.sum() - 1) < 1e-9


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
