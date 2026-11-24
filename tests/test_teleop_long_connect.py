"""teleop_long.safe_connect (#143): the long follower is connected WITHOUT dropping a held pose, a failed torque-enable stops with a clear message. Mock bus, no hardware."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot" / "arms" / "leader_stock")]
import mock_bus as B  # noqa: E402
import teleop_long as T  # noqa: E402

FOL = B.long_follower_calibration(-60.0)
POSE = {m: 2048 + 100 * i for i, m in enumerate(B.MOTORS)}


def follower(torque=1, present=POSE):
    f = B.MockFollower(FOL)
    f.bus = B.MockBus(torque={m: torque for m in B.MOTORS}, present=present)
    return f


def test_held_pose_stays_held_no_torque_change_no_configure():
    f = follower(torque=1)
    msgs = []
    T.safe_connect(f, echo=msgs.append)
    assert f.configured == 0                                   # LeRobot's configure() would have dropped the arm
    assert [e for e in f.bus.torque_log if e[0] != "goal"] == []        # torque was never switched on or off
    assert f.bus.goal == POSE                                  # goal = present: no jump when anything is driven
    assert any("kept" in m for m in msgs)


def test_goal_is_set_to_present_before_any_torque_comes_on():
    f = follower(torque=1)
    f.bus.torque["elbow_flex"] = 0
    f.bus.goal = {m: v + 500 for m, v in POSE.items()}         # a stale goal from an old session
    T.safe_connect(f, echo=lambda *_: None)
    first_torque = next(i for i, e in enumerate(f.bus.torque_log) if e[0] != "goal")
    assert f.bus.torque_log[0][0] == "goal" and first_torque >= 1
    assert f.bus.goal == POSE and f.bus.torque["elbow_flex"] == 1


def test_partly_limp_arm_only_the_limp_servos_are_switched_on():
    f = follower(torque=1)
    f.bus.torque["wrist_flex"] = 0
    T.safe_connect(f, echo=lambda *_: None)
    assert [e for e in f.bus.torque_log if e[0] != "goal"] == [("wrist_flex", 1)]
    assert f.configured == 0


def test_limp_arm_gets_configure_then_torque_on_and_goals_equal_present():
    f = follower(torque=0)
    T.safe_connect(f, echo=lambda *_: None)
    assert f.configured == 1 and all(f.bus.torque.values()) and f.bus.goal == POSE


def test_failed_torque_enable_stops_with_a_clear_message():
    f = follower(torque=1)
    f.bus.torque["elbow_flex"] = 0
    f.bus.fail_enable = {"elbow_flex"}
    with pytest.raises(T.SafeConnectError) as e:
        T.safe_connect(f, echo=lambda *_: None)
    assert "elbow_flex" in str(e.value) and "SUPPORT" in str(e.value) and "Nothing was driven" in str(e.value)


def test_failed_enable_after_configure_also_stops():
    f = follower(torque=0)
    f.bus.fail_enable = {"shoulder_lift"}
    with pytest.raises(T.SafeConnectError) as e:
        T.safe_connect(f, echo=lambda *_: None)
    assert "shoulder_lift" in str(e.value)


def test_uncalibrated_follower_is_refused_without_dropping_the_arm():
    f = follower(torque=1)
    f.is_calibrated = False
    with pytest.raises(T.SafeConnectError):
        T.safe_connect(f, echo=lambda *_: None)
    assert f.bus.disconnects == [False] and all(f.bus.torque.values())


def test_lost_packets_in_configure_are_retried():
    f = follower(torque=0)
    calls = []
    real = f.configure
    def flaky():
        calls.append(1)
        if len(calls) < 3:
            raise ConnectionError("no status packet")
        real()
    f.configure = flaky
    T.safe_connect(f, echo=lambda *_: None, sleep=lambda s: None)
    assert len(calls) == 3 and all(f.bus.torque.values())
    g = follower(torque=0)
    g.configure = lambda: (_ for _ in ()).throw(ConnectionError("no status packet"))
    with pytest.raises(ConnectionError):
        T.safe_connect(g, echo=lambda *_: None, sleep=lambda s: None)


def test_leaving_does_not_drop_the_arm():
    f = follower(torque=1)
    f.disconnect()
    assert f.bus.disconnects == [False] and all(f.bus.torque.values())


def test_record_long_connects_through_the_same_safe_path(monkeypatch):
    import record_long as R
    seen = {}
    monkeypatch.setattr(T, "open_devices", lambda a, cams=None: seen.setdefault("called", (a, cams)) and ("L", "F"))
    class A:  # minimal args: live recording without cameras
        dry_run = False; check_only = False; overhead = None; wrist = None
    assert R.open_devices_for_record(A()) == ("L", "F") and "called" in seen
