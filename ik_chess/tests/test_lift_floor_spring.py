"""#454 row 1: the long arm's powered shoulder-lift floor is a per-spring setting. The real 70 mm spring buckles below servo -20 deg, so its floor is servo -17 = planner -7 deg (DEC3, #441); a fixed spring
mount (IK_SPRING=post) keeps -55; IK_LIFT_FLOOR_DEG sets any floor. The DEFAULT (IK_SPRING unset) models the fitted spring's tendon (user decision 2026-12-04) with NO hard floor, only the shoulder
mount (user decision 2026-12-10: "Please remove any hard limits in the code that would have prevented such planning."), planned at -54 deg since the PR #610 follow-up
(user 2026-12-14). The real arm's twin keeps the Dec 10 games' -50 (IK_SPRING=none, scripts/long_arm/real_arm_defaults.sh). The stock arm is never affected."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ik_chess import arm as A  # noqa: E402
from ik_chess import scene as S  # noqa: E402


@pytest.fixture(autouse=True)
def _restore_limits(monkeypatch):
    lo0, hi0, rng0 = A.LO.copy(), A.HI.copy(), dict(S.JOINT_RANGE)
    monkeypatch.delenv("IK_SPRING", raising=False)
    monkeypatch.delenv("IK_LIFT_FLOOR_DEG", raising=False)
    yield
    A.LO[:], A.HI[:] = lo0, hi0
    S.JOINT_RANGE.update(rng0)


def _floor_deg(arm="ext:140,150"):
    S.apply_joint_limits(arm)
    return float(np.degrees(A.LO[1]))


def test_the_default_has_no_hard_floor_only_the_shoulder_mount():
    assert abs(_floor_deg() + 54.0) < 0.01         # USER DECISION 2026-12-10: no hard limit refuses the near rank (b8 needs -13..-35 deg); -54 = the mount (-54.45), 2026-12-14
    assert S.DEFAULT_LIFT_FLOOR_DEG >= -54.45      # never below the physical mount


def test_the_default_models_the_fitted_spring_and_none_drops_it(monkeypatch):
    assert S.DEFAULT_SPRING == "spring70"          # USER DECISION 2026-12-04: the simulator uses the current spring setup (its tendon; test_spring_law checks the force law)
    monkeypatch.setenv("IK_SPRING", "none")        # the Dec 10 games' twin (scripts/long_arm/real_arm_defaults.sh): no tendon, the same -50 deg floor
    assert abs(_floor_deg() + 50.0) < 0.01


def test_a_fixed_spring_mount_keeps_minus_55(monkeypatch):
    monkeypatch.setenv("IK_SPRING", "post")
    assert abs(_floor_deg() + 55.0) < 0.01


def test_the_70_mm_spring_floor_is_planner_minus_7(monkeypatch):
    monkeypatch.setenv("IK_SPRING", "spring70")      # explicit: the spring's own buckling floor (the default has none)
    assert abs(_floor_deg() + 7.0) < 0.01
    assert S.JOINT_RANGE["shoulder_lift"][0] == S.LIFT_LIMIT_LONG          # the model range keeps the post: the rest poses still exist


def test_an_explicit_floor_overrides_the_spring(monkeypatch):
    monkeypatch.setenv("IK_SPRING", "spring70")
    monkeypatch.setenv("IK_LIFT_FLOOR_DEG", "-17")
    assert abs(_floor_deg() + 17.0) < 0.01


def test_an_unknown_spring_is_an_error_not_a_silent_default(monkeypatch):
    monkeypatch.setenv("IK_SPRING", "no_such_spring")
    with pytest.raises(ValueError):
        S.apply_joint_limits("ext:140,150")


def test_the_stock_arm_ignores_the_long_arm_floor(monkeypatch):
    monkeypatch.setenv("IK_SPRING", "spring70")
    S.apply_joint_limits("stock")
    assert A.LO[1] < np.radians(-90.0)
