"""The fitted servo model (real/servo_model.py) against the team's logged runs (#141)."""
import json
from pathlib import Path

import numpy as np
import pytest

from real.servo_model import ServoModel

RUNS = Path(__file__).resolve().parents[3] / "runs"
J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
PASSING = ["test_20261121_131921", "test_20261121_132533", "test_20261121_133422"]
needs_runs = pytest.mark.skipif(not (RUNS / PASSING[0] / "log.jsonl").exists(), reason="needs the nov21 runs/ logs")


@needs_runs
@pytest.mark.parametrize("run", PASSING)
def test_model_reproduces_the_passing_slow_runs(run):
    rows = [json.loads(l) for l in open(RUNS / run / "log.jsonl")]
    t = np.array([r["t"] for r in rows])
    cmd = np.radians([r["cmd_deg"][:5] for r in rows])
    q = np.radians([r["q_deg"][:5] for r in rows])
    load = np.array([[r["Present_Load"][j] for j in J] for r in rows], float) / 10.0         # 0.1 % units -> %
    m = ServoModel()
    m.reset(q[0])
    out = [q[0]] + [m.step(cmd[i], t[i] - t[i - 1], load[i]) for i in range(1, len(t))]
    rms = np.degrees(np.sqrt(np.mean((np.array(out) - q) ** 2, 0)))
    assert rms.max() < 0.8, f"model vs measured rms {rms.round(2)} deg"
    assert not m.stalled.any()


@needs_runs
def test_model_reproduces_the_failed_elbow_run_runaway():
    """runs/20261121_130855: the elbow commanded 23.8 deg/s; its lag ran away to 21 deg. The model's stall branch (one failing run: a hypothesis) must run away too."""
    rows = [json.loads(l) for l in open(RUNS / "20261121_130855" / "joints.jsonl")]
    t = np.array([r["t"] for r in rows])
    cmd = np.array([r["cmd"][:5] for r in rows])
    meas = np.array([r["meas"][:5] for r in rows])
    m = ServoModel()
    m.reset(meas[0])
    out = [meas[0]] + [m.step(cmd[i], t[i] - t[i - 1], np.array([0, 0, 14.0, 0, 0])) for i in range(1, len(t))]
    assert abs(np.degrees(cmd[-1, 2] - np.array(out)[-1, 2])) > 15.0


def test_the_team_validated_elbow_speed_does_not_stall_and_the_failed_one_does():
    def lag_after(dps, secs=4.0):
        m = ServoModel()
        m.reset(np.zeros(5))
        c = 0.0
        for _ in range(int(secs / 0.02)):
            c += np.radians(dps) * 0.02
            m.step(np.array([0, 0, c, 0, 0.0]), 0.02, np.array([0, 0, 14.0, 0, 0]))
        return np.degrees(abs(c - m.q[2])), bool(m.stalled[2])
    lag, stalled = lag_after(-11.4)       # the elbow's loaded direction (gravity and motion add, as in the failed run)
    assert not stalled and lag < 5.0, (lag, stalled)
    lag, stalled = lag_after(-25.0)
    assert stalled and lag > 15.0, (lag, stalled)
