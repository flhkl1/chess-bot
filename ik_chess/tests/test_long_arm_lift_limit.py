"""Long arm: the powered shoulder_lift limit is -55 deg (PR #151: the steel spring-pin anchor stack touches the upper-arm plates at lift <= -60 deg with the elbow folded). Not for the stock arm."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ik_chess import arm as A
from ik_chess import scene as S


def test_long_arm_plans_never_go_below_minus_55_deg():
    lo0 = A.LO.copy()
    try:
        S.apply_joint_limits("ext:140,150")
        assert abs(A.LO[1] - S.LIFT_PLAN_LIMIT_LONG) < 1e-9 and abs(np.degrees(A.LO[1]) + 55.0) < 0.01
        assert S.JOINT_RANGE["shoulder_lift"][0] == S.LIFT_LIMIT_LONG          # the model range keeps the post: the rest poses exist
    finally:
        A.LO[:] = lo0


def test_stock_arm_keeps_its_own_lift_range():
    lo0 = A.LO.copy()
    try:
        S.apply_joint_limits("stock")
        assert A.LO[1] < np.radians(-90.0)
    finally:
        A.LO[:] = lo0
