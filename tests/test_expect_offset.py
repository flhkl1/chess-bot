"""RealWorld.expect_offset (real_world.py): the limit on a step the loop asks for on purpose (a look from beside the piece).
2026-12-20 (game1220a, Nxd1): the queen's nadir look over d1 asked for 51-52 mm on every try, against the old 50 mm limit, and
every try stopped before the grasp (game1219a's Bf4 from c1 stopped the same way at 50 mm). The limit is now 70 mm."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "closed_loop"))
pytest.importorskip("torch")      # real_world imports controller and perceive, which need torch and cv2
pytest.importorskip("cv2")
import real_world as RW  # noqa: E402


def world():
    w = object.__new__(RW.RealWorld)      # only the fields expect_offset uses
    w.anchor = [np.zeros(3), np.array([0.01, 0.0, 0.0])]
    w.step_extra = 0.0
    return w


def test_rank_one_nadir_step_is_allowed():
    w = world()
    w.expect_offset([0.0, 0.052])
    assert w.step_extra == pytest.approx(0.052)
    assert len(w.anchor) == 4 and np.allclose(w.anchor[2], [0.0, 0.052, 0.0])


def test_coming_back_keeps_the_anchors():
    w = world()
    w.expect_offset([0.0, -0.052], back=True)
    assert len(w.anchor) == 2 and w.step_extra == pytest.approx(0.052)


def test_a_step_over_70_mm_stops_the_loop():
    with pytest.raises(RW.LoopAbort, match="over 70 mm"):
        world().expect_offset([0.05, 0.05])     # 70.7 mm
