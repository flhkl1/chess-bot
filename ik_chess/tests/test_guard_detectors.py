"""#451: the guarded move's contact detectors must not fire on quantised or repeated readings or on a large pose-dependent lag during a free descent, and must fire within the window when the measured
advance stops. Pure numpy."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.guard import JointStallDetector, WindowedStallDetector  # noqa: E402

V, DT = 4.0, 0.02                       # mm/s commanded descent, s per tick
STEP = V * DT                           # mm per tick


def _run(det, n, contact_at=None, lag_mm=0.0, count_mm=0.0, repeat=0, win_ticks=None):
    """Feed a free descent (measured follows the command with a constant lag, quantised to count_mm, each reading repeated `repeat` extra ticks every few ticks); stop at contact_at (measured frozen)."""
    fired = None
    z_cmd0, z_meas0 = 100.0, 100.0 - lag_mm
    held = z_meas0
    for k in range(n):
        zc = z_cmd0 - STEP * k
        zm = z_meas0 - STEP * k
        if contact_at is not None and k >= contact_at:
            zm = z_meas0 - STEP * contact_at
        if count_mm:
            zm = np.floor(zm / count_mm) * count_mm
        if repeat and k % 5 in range(1, 1 + repeat):
            zm = held                                  # stale reading
        held = zm
        if det.update(zm, zc) and fired is None:
            fired = k
    return fired


def test_a_free_descent_with_count_sized_steps_and_repeated_readings_never_fires():
    det = WindowedStallDetector(win=25, min_cmd=2.0, frac=0.3, sustain=3)
    assert _run(det, 400, count_mm=0.5, repeat=2) is None


def test_a_large_constant_lag_is_not_contact():
    det = WindowedStallDetector(win=12, min_cmd=0.8, frac=0.3, sustain=3)
    assert _run(det, 300, lag_mm=6.0) is None


def test_a_stalled_measured_descent_fires_within_the_window():
    det = WindowedStallDetector(win=12, min_cmd=0.8, frac=0.3, sustain=3)
    f = _run(det, 300, contact_at=100, lag_mm=2.0)
    assert f is not None and 100 < f <= 100 + 12 + 3 + 2, f


def test_a_two_tick_repeat_cannot_satisfy_the_sustained_window_rule():
    det = WindowedStallDetector(win=12, min_cmd=0.8, frac=0.3, sustain=3)
    assert _run(det, 300, repeat=2) is None


def test_the_joint_detector_fires_on_a_stall_and_not_on_a_free_move_with_per_joint_lag():
    n = 5
    det = JointStallDetector(n, win=12, min_cmd=np.array([0.002, 0.002, 0.002, 0.004, 0.004]), frac=0.3, sustain=3)
    fired = None
    for k in range(200):
        qc = np.array([0.0, 0.0, -0.0006 * k, 0.0003 * k, 0.0])
        lag = np.array([0.0, 0.0, 0.02, 0.05, 0.0])                # a different lag per joint
        qm = qc - lag
        if k >= 120:
            qm = np.array([0.0, 0.0, -0.0006 * 120, 0.0003 * 120, 0.0]) - lag
        if det.update(qm, qc) and fired is None:
            fired = k
    assert fired is not None and 120 < fired <= 120 + 12 + 3 + 2, fired
    det2 = JointStallDetector(n, win=12, min_cmd=0.002, frac=0.3, sustain=3)
    assert not any(det2.update(np.array([0, 0, -0.0006 * k, 0.0003 * k, 0.0]) - 0.03, np.array([0, 0, -0.0006 * k, 0.0003 * k, 0.0])) for k in range(200))
