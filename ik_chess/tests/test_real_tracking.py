"""#478 (parent #454 rows 4-6): the sim's servo must track a command like the REAL long arm did.
The commanded joint streams of the four Dec 3 runs (tests/data/real_tracking_dec3.npz, Jack's long arm, 23 000 ticks) are replayed through the sim's default servo and compared with what the real arm measured.
Tolerances were written into #478 BEFORE the fix, from the real run-to-run spread, and are never loosened:
 1. per-joint rms of (cmd - sim) within +-25 % of the pooled real rms (roll +-40 %);
 2. tool-tip error (FK cmd vs FK result) over the free-space phases (descent / close / release excluded: board contact): mean within 1.5 mm and p95 within 3 mm of the real arm's;
 3. lift, elbow, flex: correlation of the sim lag series with the real one >= 0.5 and rms(sim - meas) <= 0.8 x rms(cmd - meas).
Checks 1-3 here are in-sample for the shipped model; its leave-one-run-out numbers are in scripts/fit_long_tracking.py's output (#478). IK_REAL_SERVO=0 (the old ideal servo) must FAIL this test (test_ideal_servo_fails)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import realtrack as R  # noqa: E402

DATA = Path(__file__).parent / "data" / "real_tracking_dec3.npz"
CONTACT = ("descent", "close", "release")


def _replay_all(monkeypatch, real_servo):
    monkeypatch.setenv("IK_REAL_SERVO", "1" if real_servo else "0")
    monkeypatch.delenv("IK_SERVO", raising=False)
    runs = R.load_fixture(DATA)
    cmd, meas, sim, free = [], [], [], []
    srv = None
    for run in runs.values():
        q, srv = R.replay_in_sim(run["cmd"], start=run["meas"][0])
        cmd.append(run["cmd"]); meas.append(run["meas"]); sim.append(q); free.append(~np.isin(run["phase"], CONTACT))
    return np.concatenate(cmd), np.concatenate(meas), np.concatenate(sim), np.concatenate(free), srv


def _verdict(cmd, meas, sim, free, srv):
    bad = []
    real_e, sim_e, gap = cmd - meas, cmd - sim, sim - meas
    rms = lambda e, j: float(np.degrees(np.sqrt((e[:, j] ** 2).mean())))
    for j, n in enumerate(R.JOINTS):
        tol = 0.40 if n == "roll" else 0.25
        r, s = rms(real_e, j), rms(sim_e, j)
        if abs(s - r) > tol * r:
            bad.append(f"{n}: sim rms {s:.2f} deg vs real {r:.2f} (+-{tol:.0%})")
    tr, ts = R.tip_error_mm(srv, cmd[free], meas[free]), R.tip_error_mm(srv, cmd[free], sim[free])
    if abs(ts.mean() - tr.mean()) > 1.5:
        bad.append(f"tip mean {ts.mean():.1f} mm vs real {tr.mean():.1f} (+-1.5)")
    if abs(np.percentile(ts, 95) - np.percentile(tr, 95)) > 3.0:
        bad.append(f"tip p95 {np.percentile(ts, 95):.1f} mm vs real {np.percentile(tr, 95):.1f} (+-3)")
    for j, n in ((1, "lift"), (2, "elbow"), (3, "flex")):
        c = float(np.corrcoef(real_e[:, j], sim_e[:, j])[0, 1])
        if not c >= 0.5:
            bad.append(f"{n}: lag correlation {c:.2f} < 0.5")
        if rms(gap, j) > 0.8 * rms(real_e, j):
            bad.append(f"{n}: rms(sim - meas) {rms(gap, j):.2f} > 0.8 x real {rms(real_e, j):.2f}")
    return bad


def test_default_servo_tracks_like_the_real_arm(monkeypatch):
    bad = _verdict(*_replay_all(monkeypatch, True))
    assert not bad, "; ".join(bad)


def test_ideal_servo_fails(monkeypatch):
    """The comparison has teeth: the old ideal servo (IK_REAL_SERVO=0) is outside every tolerance."""
    assert len(_verdict(*_replay_all(monkeypatch, False))) >= 8
