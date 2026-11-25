import inspect
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "reader2"))
import calibrate as C
import orientation as OR
import view_warnings as VW

PARAMS = {"tau": {"0": 1.7, "1": 1.4, "2": 1.9, "3": None}}


def test_layout_cue_is_the_default():
    assert inspect.signature(OR.orientation_probs).parameters["use_layout"].default is True
    F = np.array([[0.2, 0.3], [-0.2, -0.3], [0.2, -0.3], [-0.2, 0.3]])
    w = np.array([5.1, 3.3])
    assert np.array_equal(OR.orientation_probs(F, w), OR.orientation_probs(F, w, use_layout=True))
    assert not np.allclose(OR.orientation_probs(F, w), OR.orientation_probs(F, 5.7, use_layout=False))


def test_still_abstains_when_the_cues_disagree():
    F = np.array([[0.2, -0.05], [-0.2, 0.05], [0.2, 0.05], [-0.2, -0.05]])  # parity says {0, 2}, layout is a coin flip
    p = OR.orientation_probs(F, np.array([5.1, 3.3]))
    oc, _ = OR.oriented_conf(np.full(4, 0.97), np.arange(256).reshape(4, 64), p)
    assert oc.max() < 0.9
    assert any("orientation not determined" in m for m in VW.orientation_warnings(oc))


def test_too_steep_view_gives_a_plain_user_facing_warning():
    L = np.random.default_rng(0).normal(0, 3, (64, 13))
    _, info = C.apply_view_aware(L, 80.0, PARAMS, T0=1.0, bias=np.zeros(13))
    msgs = VW.view_warnings(80.0, info, board_conf=0.99)
    assert any(m.startswith("view too steep / reading not trusted:") and "80 deg" in m and "uncalibrated: probe" in m for m in msgs)


def test_calibrated_confident_view_has_no_warning():
    L = np.random.default_rng(1).normal(0, 3, (64, 13))
    _, info = C.apply_view_aware(L, 50.0, PARAMS, T0=1.0, bias=np.zeros(13))
    assert VW.view_warnings(50.0, info, board_conf=0.97) == []


def test_below_the_confidence_gate_says_so():
    msgs = VW.view_warnings(50.0, {"trusted": True, "reason": "x"}, board_conf=0.40, n_probe=12)
    assert any(m.startswith("reading not trusted:") and "0.40" in m and "12 squares" in m for m in msgs)


def test_reading_warnings_end_to_end():
    rng = np.random.default_rng(2)
    P = C.softmax(rng.normal(0, 1.0, (64, 13)))  # an unsure reading at a steep view
    _, info = C.apply_view_aware(np.log(P), 80.0, PARAMS, T0=1.0, bias=np.zeros(13))
    msgs = VW.reading_warnings(P, 80.0, info, oriented_conf=[0.3, 0.3, 0.02, 0.02])
    kinds = [m.split(":")[0] for m in msgs]
    assert kinds == ["view too steep / reading not trusted", "reading not trusted", "orientation not determined"]
    confident = np.full((64, 13), 1e-6); confident[:, 0] = 1 - 12e-6
    assert VW.reading_warnings(confident, 50.0, {"trusted": True}, oriented_conf=[0.99, 0, 0, 0]) == []
