import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import real  # noqa: E402,F401


import numpy as np  # noqa: E402
import pytest  # noqa: E402


@pytest.fixture(autouse=True, scope="module")
def _restore_planner_globals():
    """Twin() mutates ik_chess.arm.HOME_Q / LO / HI IN PLACE (the team's parking pose, narrowed planning limits). A stock-rig test module must not leak them into the next module (the long-arm session
    tests then started from the stock parking pose and were refused by the joint-range guard)."""
    from ik_chess import arm as A
    saved = (A.HOME_Q.copy(), A.LO.copy(), A.HI.copy(), A.HOME_FIXED)
    yield
    A.HOME_Q[:], A.LO[:], A.HI[:], A.HOME_FIXED = saved
