"""#414: the soft servo loop (IK_SERVO=ff, #111) must follow the environment at the moment the world is built, the same moment scene.py reads the actuator gains.
`Servo.SERVO_FF` / `SERVO_KP` / `SERVO_KV` used to be read once at IMPORT: a process that imported the planner first and set IK_SERVO=ff later (every pytest run that parametrises the servo) got the
soft gains WITHOUT the inverse-dynamics feed-forward, which cannot hold the arm ('MOVE FAILED' on a plain long-arm e2e4, 142 ticks).
Run from ik_chess/: python -m pytest tests/test_servo_env.py -q   (about 1 GB: a stock-size world is built four times)"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _arm_gain_and_ff(w):
    gain = float(w.m.actuator_gainprm[w.srv.rb["act"][1], 0])      # shoulder_lift position gain
    return gain, w.srv.SERVO_FF, w.srv.SERVO_KP, w.srv.SERVO_KV


def _world():
    return SimWorld(layout_for(0.040, "extended", two_robots=True), seed=1, arm="extended")


def test_the_feed_forward_follows_the_environment_at_world_build_time(monkeypatch):
    monkeypatch.delenv("IK_SERVO", raising=False)
    monkeypatch.delenv("IK_SERVO_KP", raising=False)
    monkeypatch.delenv("IK_SERVO_KV", raising=False)
    gain, ff, kp, kv = _arm_gain_and_ff(_world())
    assert gain > 500 and not ff                                   # the vendored stiff actuators, no feed-forward
    monkeypatch.setenv("IK_SERVO", "ff")                           # set AFTER the planner was imported
    gain, ff, kp, kv = _arm_gain_and_ff(_world())
    assert gain == pytest.approx(20.0) and ff and kp == pytest.approx(20.0) and kv == pytest.approx(1.5), (gain, ff, kp, kv)
    monkeypatch.setenv("IK_SERVO_KP", "9")
    gain, ff, kp, kv = _arm_gain_and_ff(_world())
    assert gain == pytest.approx(9.0) and ff and kp == pytest.approx(9.0), (gain, ff, kp)
    monkeypatch.delenv("IK_SERVO")
    monkeypatch.delenv("IK_SERVO_KP")
    gain, ff, kp, kv = _arm_gain_and_ff(_world())
    assert gain > 500 and not ff                                   # and back: no soft state leaks into the next world
