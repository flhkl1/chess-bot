"""Regression for two failures that cost hours: (1) Skills.flush() logs srv.last_run, which was missing after a trivial/empty path under the servo modes
(AttributeError in t_boardscan), (2) IK_SLIM_TIPS=1 could not build the scene (missing fingertips_geometry.json).
Run from ik_chess/: python -m pytest tests/test_servo_slim.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import Servo  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.mark.parametrize("ff", [False, True])
def test_flush_in_every_servo_mode(ff, monkeypatch):
    monkeypatch.setattr(Servo, "SERVO_FF", ff)
    L = layout_for(0.040, "extended", two_robots=True)
    w = SimWorld(L, seed=1, arm="extended")
    w.reset_arms()
    mo = Skills(w, 0, log=lambda *a: None)
    mo.flush()                                                   # nothing queued
    q = mo.srv.q_cmd.copy()
    mo._go([q, q.copy()])                                        # a path of identical points (the trivial-path branch)
    q2 = q.copy()
    q2[0] += 0.05
    mo._go([q, q2])                                              # a real, short move
    assert hasattr(mo.srv, "last_run") and "T" in mo.srv.last_run and "L" in mo.srv.last_run
    assert np.abs(mo.srv.q()[0] - q2[0]) < 0.03


def test_scene_builds_with_slim_tips(monkeypatch):
    monkeypatch.setenv("IK_SLIM_TIPS", "1")
    L = layout_for(0.057, "long", two_robots=True)
    w = SimWorld(L, seed=1, arm="long")
    names = [w.m.geom(i).name or w.m.mesh(w.m.geom_dataid[i]).name for i in range(w.m.ngeom) if w.m.geom_type[i] == 7]
    assert any("slim_tip" in n for n in names), "no slim fingertip collision geoms in the model"
