"""The move loop end to end without a checkpoint: the simulator robot, and a fake real-time robot."""

import os
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot"), os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))]
if not Path(os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))).exists():
    pytest.skip("needs Kripner's vla-chess (third_party/vla-chess or $VLA_CHESS), which is not vendored in this repo", allow_module_level=True)

from policy_runner import StubRunner  # noqa: E402
from robots import ready_wire, state_from_wire  # noqa: E402
from run_policy import run_move  # noqa: E402

PROMPT = "Move the king from e2 to b3"


def test_sim_robot_runs_a_whole_move():
    pytest.importorskip("mujoco")
    from robots import SimRobot

    robot = SimRobot(king="e2")
    images, state = robot.observe()
    assert images["overhead"].shape == (360, 640, 3) and images["wrist"].dtype == np.uint8
    np.testing.assert_allclose(state[:5], state_from_wire(ready_wire())[:5], atol=0.5)
    stages = []
    end, secs = run_move(robot, StubRunner(), PROMPT, log=lambda s: stages.append(s.split()[-1]))
    assert end == "done" and secs < 5
    assert stages == ["approach", "pick", "transport", "place", "home"]
    assert robot.king_square() == "e2"   # the stub never touches it


class FakeRealtimeRobot:
    """Real-time robot with no hardware: holds READY, records what it is sent."""

    realtime = True

    def __init__(self):
        self.sent = []
        self.s = state_from_wire(ready_wire())

    def observe(self):
        img = np.zeros((72, 128, 3), np.uint8)
        return {"overhead": img, "wrist": img}, self.s.copy()

    def state(self):
        return self.s.copy()

    def act(self, a6):
        self.sent.append(np.asarray(a6))

    def tick(self, t_next):
        time.sleep(max(0.0, t_next - time.monotonic()))


def test_realtime_loop_with_slow_planning_still_finishes():
    robot = FakeRealtimeRobot()
    runner = StubRunner(plan_s=0.15)   # ~2 ticks of latency at 15 Hz
    t0 = time.monotonic()
    end, secs = run_move(robot, runner, PROMPT, timeout_s=10)
    assert end == "done"
    assert time.monotonic() - t0 < 6
    assert len(robot.sent) > 10
