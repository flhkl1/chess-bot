"""confirm_choice (controller.py, 2026-12-20): the post-release read checked against the read from straight above."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "closed_loop"))
pytest.importorskip("torch")      # controller imports perceive, which needs torch and cv2
pytest.importorskip("cv2")
from controller import confirm_choice  # noqa: E402

A = 0.008


def test_no_read_from_above_keeps_the_side_read():
    xy, v = confirm_choice([0.0, 0.0254], None, A)
    assert v == "unconfirmed" and np.allclose(xy, [0.0, 0.0254])


def test_agreeing_reads_are_averaged():
    xy, v = confirm_choice([0.016, 0.0], [0.012, 0.0], A)
    assert v == "agrees" and np.allclose(xy, [0.014, 0.0])


def test_a_side_misread_is_replaced_by_the_view_from_above():
    # game1219c c3: the side read 25 mm off; a knight from above reads within a few mm of where it was set down
    xy, v = confirm_choice([-0.0254, 0.0074], [0.002, -0.001], A)
    assert v == "replaced" and np.allclose(xy, [0.002, -0.001])


def test_the_agree_limit_is_inclusive():
    xy, v = confirm_choice([0.0, 0.0], [0.008, 0.0], A)
    assert v == "agrees"
