"""lift_check: pure-function tests on tiny constructed arrays, the log-only hook, and a LOCAL-ONLY test on the real nov21 wrist clips
(never committed; skipped when the folder is absent, e.g. on CI)."""
import os
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from real import lift_check as L

W, H = 320, 180


def textured(seed):
    rng = np.random.default_rng(seed)
    return cv2.GaussianBlur((rng.random((H, W)) * 255).astype(np.uint8), (0, 0), 2.0)


def scene(shift, seed=0):
    """background texture that moves with `shift` (rows of the whole image) but with a fixed object painted in the ROI"""
    bg = np.roll(textured(seed), shift, axis=1)
    x0, x1, y0, y1 = L.roi_box()
    return bg, (x0, x1, y0, y1)


def frames(held, n=3, moving=True):
    out = []
    obj = textured(99)
    for k in range(n):
        bg, (x0, x1, y0, y1) = scene(7 * k if moving else 0, seed=1)
        f = bg.copy()
        if held:
            f[y0:y1, x0:x1] = obj[y0:y1, x0:x1]        # a piece: same pixels in the ROI in every frame
        else:
            f[y0:y1, x0:x1] = np.roll(bg, 5 * k, axis=0)[y0:y1, x0:x1]      # scenery in the ROI that moves with the background
        out.append(cv2.cvtColor(f, cv2.COLOR_GRAY2BGR))
    return out


def test_roi_box_geometry():
    assert L.roi_box((0.5, 0.75, 0.5, 1.0), (320, 180)) == (160, 240, 90, 180)
    x0, x1, y0, y1 = L.roi_box(size=(320, 180))
    assert 0 <= x0 < x1 <= 320 and 0 <= y0 < y1 <= 180
    # the ROI sits in the lower middle, below the background rows
    assert x0 > 320 * 0.4 and x1 < 320 * 0.7 and y0 > L.BG_ROWS * 180
    # degenerate / out-of-range ROI is clipped to at least 2 px
    a, b, c, d = L.roi_box((1.5, 2.0, 1.5, 2.0), (320, 180))
    assert b - a >= 2 and d - c >= 2 and b <= 320 and d <= 180


def test_ncc_basics():
    a = np.arange(100.0)
    assert L.ncc(a, a) == pytest.approx(1.0)
    assert L.ncc(a, -a) == pytest.approx(-1.0)
    assert L.ncc(a, np.ones(100)) == 0.0            # flat -> 0, no division by zero


def test_held_vs_empty_vs_still():
    held, score_h, f = L.piece_in_jaws(frames(True))
    assert held is True and score_h > L.HELD_THRESHOLD
    empty, score_e, _ = L.piece_in_jaws(frames(False))
    assert empty is False and score_e < score_h
    undet, _, f = L.piece_in_jaws(frames(True, moving=False))      # the scene did not change: cannot tell
    assert undet is None and "did not move" in f["reason"]


def test_decision_at_threshold():
    assert L.decide(L.HELD_THRESHOLD + 1e-6, 0.0) is True
    assert L.decide(L.HELD_THRESHOLD, 0.0) is False                # strictly greater is held
    assert L.decide(L.HELD_THRESHOLD - 1e-6, 0.0) is False
    assert L.decide(0.99, L.BG_STILL + 1e-6) is None
    assert L.decide(0.99, L.BG_STILL) is True


def test_rgb_flag_and_gray_input():
    fr = frames(True)
    assert L.piece_in_jaws([f[..., ::-1] for f in fr], rgb=True)[0] is True
    assert L.piece_in_jaws([f[..., 0] for f in fr])[0] is True      # gray frames are accepted


@pytest.mark.parametrize("bad", [None, [], [np.zeros((H, W, 3), np.uint8)], [np.zeros((2, 2, 3), np.uint8)] * 3, ["x", "y"], [np.zeros((4, 4, 4, 4))] * 2, 5])
def test_never_raises_on_bad_input(bad):
    held, score, feats = L.piece_in_jaws(bad)
    assert held is None and isinstance(score, float) and "reason" in feats


def test_flat_frames_are_undetermined_or_not_held():
    flat = [np.full((H, W, 3), 128, np.uint8)] * 3
    held, _, _ = L.piece_in_jaws(flat)
    assert held in (None, False)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def run_hook(fr, phases, gap=L.FRAME_GAP_S, grab=None):
    ev, clk, it = [], Clock(), iter(fr)
    hook = L.LiftCheckHook(grab or (lambda: next(it)), lambda kind, **kw: ev.append((kind, kw)), now=clk, rgb=False)
    for i, ph in enumerate(phases):
        clk.t = i * gap * 0.5                       # two ticks per frame gap
        assert hook("tick", (i, None, None, ph)) is None
    return ev


def test_hook_logs_one_event_per_lift():
    ev = run_hook(frames(True), ["close"] * 2 + ["lift"] * 12 + ["carry"] * 3)
    assert [k for k, _ in ev] == ["lift_check"]
    kw = ev[0][1]
    assert kw["held"] is True and kw["log_only"] is True and kw["n_frames"] == L.N_FRAMES
    ev = run_hook(frames(False), ["lift"] * 12)
    assert ev[0][1]["held"] is False


def test_hook_rearms_for_the_next_lift():
    ph = ["lift"] * 6 + ["carry"] * 2 + ["lift"] * 6
    fr = frames(True, n=3) + frames(False, n=3)
    ev = run_hook(fr, ph)
    assert [kw["held"] for _, kw in ev] == [True, False]


def test_hook_phase_ending_early_logs_undetermined():
    ev = run_hook(frames(True), ["lift", "lift", "carry"])
    assert len(ev) == 1 and ev[0][1]["held"] is None and "phase ended" in ev[0][1]["reason"]


def test_hook_grabs_at_most_once_per_gap_and_not_outside_lift():
    n = []
    run_hook(frames(True), ["transit"] * 5 + ["lift"] * 3, grab=lambda: n.append(1) or frames(True)[0])
    assert len(n) == 2                                # lift ticks at 2.5, 3.0, 3.5 gaps/2: grabs at the first and one full gap later, none during 'transit'


def test_hook_never_raises():
    def boom():
        raise RuntimeError("camera gone")
    ev = run_hook([], ["lift"] * 5, grab=boom)
    assert ev == []
    hook = L.LiftCheckHook(lambda: None, lambda *a, **k: 1 / 0, now=Clock())
    for x in (("tick", (0, None, None, "lift")), ("tick", ()), ("abort", "why"), ("tick", "garbage")):
        assert hook(*x) is None


# ---- LOCAL ONLY: real nov21 wrist clips (they show people: never committed) -------------------------------------------------------
CLIPS = Path(os.environ.get("LIFT_CHECK_CLIPS", Path.home() / ".cache/claude-scratch/grasp/lift/clips"))


@pytest.mark.skipif(not CLIPS.is_dir() or not any(CLIPS.glob("*/c*/meta.json")), reason="local-only: real wrist clips not present (never committed)")
def test_real_clips_pooled_numbers():
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
    import lift_check_eval as E
    S = E.samples(str(CLIPS))
    c, _ = E.confusion(S, L.HELD_THRESHOLD)
    p, r, s = E.pr(c)
    # numbers of docs/lift_check.md (pooled over train + test runs): held recall >= 0.95, specificity >= 0.9, precision >= 0.95
    assert r >= 0.95 and s >= 0.9 and p >= 0.95, (c, p, r, s)
