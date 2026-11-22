"""global_detect must stop searching once a grid explains the visible corners (Jack's fix 5035baf9).

On real frames the arm hides a few inner corners, so the correct grid scores 43-44 of 49 and the old
fixed threshold of 45 never fired: every remaining sub-grid pattern was searched (slow, and a smaller
aliased grid could win). Synthetic stand-in: a clean 8x8 board with the arm's shadow as grey blobs
hiding about five inner corners.
"""
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "board"))
import detect  # noqa: E402


EXIT_SCORE = 40  # the fix's threshold (was a fixed 45)


def _board(occlude):
    sq, m = 70, 90
    img = np.full((sq * 8 + 2 * m,) * 2, 120, np.uint8)
    for r in range(8):
        for c in range(8):
            img[m + r * sq:m + (r + 1) * sq, m + c * sq:m + (c + 1) * sq] = 235 if (r + c) % 2 == 0 else 25
    if occlude:  # inner corner (i, j) sits at (m + i*sq, m + j*sq), i, j = 1..7
        for (i, j) in [(2, 3), (3, 3), (3, 4), (4, 4), (5, 5)]:
            cv2.circle(img, (m + i * sq, m + j * sq), 32, 120, -1)
    return img


def _run(img, monkeypatch):
    seen = set()
    orig = detect._grid_finders

    def spy(tries):
        seen.add(len(seen))  # one entry per sub-grid pattern visited
        return orig(tries)

    monkeypatch.setattr(detect, "_grid_finders", spy)
    out = detect.global_detect(img)
    return out, len(seen)


def test_clean_board_exits_after_first_pattern(monkeypatch):
    out, visited = _run(_board(False), monkeypatch)
    assert out[0] is not None and out[1] >= EXIT_SCORE
    assert visited < len(detect.SUBGRIDS)


def test_board_with_hidden_corners_still_exits_early(monkeypatch):
    out, visited = _run(_board(True), monkeypatch)
    assert out[0] is not None
    assert EXIT_SCORE <= out[1] < 45, out[1]  # score is between the new (40) and the old (45) thresholds
    assert visited < len(detect.SUBGRIDS), "searched every sub-grid pattern"
