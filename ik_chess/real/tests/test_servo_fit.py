"""The fitted servo TRACKING model (real/servo_model.FIT189, #189) on a run it never saw.

Held-out run: the game 20261121_184503 (plans `move g7g6` and `move f8g7`; the castling `move e8g8` of the same game is left out: its elbow ran away to a 15 deg lag at the end, a fault the model does not claim to predict, fixture data/servo_fit_heldout_184503.npz: command, measured joints, gravity torque at the command, TCP height). FIT189 was fitted on the other 25 clean
runs. The tests fail if the fit degrades: lag rms per joint, and the guard's own metric (high-passed TCP / distal-geom deviation, replay.py's EMA) in the near-piece phases: amplitude ratio, correlation and rms against what the arm did.
The older direction-dependent model (DIR_GAIN / DIR_TAU) must FAIL the same guard thresholds: that is what the test is for (it under-predicted the amplitude by 40 %).
Run from ik_chess/: python -m pytest real/tests/test_servo_fit.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import numpy as np
import pytest

from real.servo_model import FIT189, LagPredictor, TrackingParams, TrackingState, predicted_measured, tracking_lag_series, tracking_params

DATA = np.load(Path(__file__).parent / "data" / "servo_fit_heldout_184503.npz")
PLANS = ("move_f8g7", "move_g7g6")
ROOT = Path(__file__).resolve().parents[3]


def seg(k):
    return {f: DATA[f"{k}/{f}"] for f in ("t", "cmd", "meas", "gc", "tcp_m")}


def test_batch_and_tick_by_tick_forms_agree():
    for k in PLANS:
        d = seg(k)
        batch = tracking_lag_series(d["t"], d["cmd"][:, :5], d["gc"], FIT189)
        st = TrackingState(FIT189)
        tick = np.array([st.lag(d["cmd"][i, :5], d["gc"][i], d["t"][i] - d["t"][i - 1] if i else 0.0) for i in range(len(d["t"]))])
        assert np.abs(batch - tick).max() < 1e-12


def test_lag_rms_per_joint_on_the_held_out_run():
    """cmd - measured, rad -> deg: pan / lift / elbow / flex / roll. Measured on this run with FIT189: see the bounds (1.25x the worst of the two plans: 0.19 0.57 0.31 0.18 0.21 deg)."""
    bound = np.array([0.25, 0.71, 0.40, 0.25, 0.26])
    for k in PLANS:
        d = seg(k)
        res = (d["cmd"][:, :5] - d["meas"][:, :5]) - tracking_lag_series(d["t"], d["cmd"][:, :5], d["gc"], FIT189)
        res = res - res.mean(0)                  # the standing offset of a plan (the arm starts it resting on its stops, with no droop) is removed by the guard as well: this is the shape error
        rms = np.degrees(np.sqrt((res ** 2).mean(0)))
        assert (rms < bound).all(), (k, rms.round(3), bound)


def test_hysteresis_is_what_closes_the_amplitude_gap():
    """Without the stick zone (play0 = play_per_nm = 0) the model is the old kind of model: the lag at a direction reversal is missing."""
    d = seg("move_f8g7")
    full = tracking_lag_series(d["t"], d["cmd"][:, :5], d["gc"], FIT189)
    nop = tracking_lag_series(d["t"], d["cmd"][:, :5], d["gc"], TrackingParams(FIT189.grav_rad_per_nm, FIT189.vel_tau_s, FIT189.vel_ema_s, (0.0,) * 5, (0.0,) * 5))
    assert np.degrees(np.abs(full - nop)[:, 1:4].max()) > 1.0        # the stick zone moves lift / elbow / flex by over 1 deg somewhere


def test_config_names_the_model():
    assert tracking_params("tracking") is FIT189 and tracking_params("dir_gain") is None
    with pytest.raises(ValueError):
        tracking_params("env")


def test_lag_predictor_tracking_form_matches_batch():
    d = seg("move_f8g7")
    gt = {tuple(np.round(d["cmd"][i, :5], 12)): d["gc"][i] for i in range(len(d["t"]))}
    lp = LagPredictor(lambda q5: gt[tuple(np.round(q5, 12))], 0.04, tracking=FIT189)
    got = np.array([lp.lag(d["cmd"][i, :5]) for i in range(60)])
    want = tracking_lag_series(np.arange(60) * 0.04, d["cmd"][:60, :5], d["gc"][:60], FIT189)
    assert np.abs(got - want).max() < 1e-12


@pytest.fixture(scope="module")
def twin():
    from real.boardlayout import load_model
    from real.config import Config
    from real.session import DRY, Session
    if not (ROOT / "calib" / "ik_real.json").exists():
        pytest.skip("the nov21 calibration (calib/ik_real.json) is not checked out")
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    return Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None).twin


def _hp(tw, ref, e, t, T=1.0):
    ema, out = e[0].copy(), np.zeros(len(ref))
    for i in range(len(ref)):
        if i:
            dt = min(float(t[i] - t[i - 1]), 0.5)
            ema = ema + dt / (T + dt) * (e[i] - ema)
        out[i] = 1000.0 * np.linalg.norm(tw.points_of(ref[i] + (e[i] - ema)) - tw.points_of(ref[i]), axis=1).max()
    return out


def _guard_metrics(tw, which):
    hm_all, hp_all = [], []
    for k in PLANS:
        d = seg(k)
        t, c, m = d["t"], d["cmd"][:, :5], d["meas"][:, :5]
        ref = c - (c[0] - m[0])
        hm = _hp(tw, ref, m - ref, t)
        if which == "new":
            pm = c - tracking_lag_series(t, c, d["gc"], FIT189)
        else:
            pm = predicted_measured(d["cmd"], float(np.median(np.diff(t))), tw.sag.gravity_torque)[:, :5]
        refp = c - (c[0] - pm[0])
        hp = _hp(tw, refp, pm - refp, t)
        near = d["tcp_m"][:, 2] < 0.055                          # near-piece rows of the old logs (no planned clearance logged): the TCP is within 55 mm of the board
        jaw = d["cmd"][:, 5]
        for i in range(1, len(t)):
            if abs(jaw[i] - jaw[max(0, int(np.searchsorted(t, t[i] - 0.5)))]) > 0.02:
                near |= (t >= t[i] - 1.5) & (t <= t[i] + 1.5)
        hm_all.append(hm[near]); hp_all.append(hp[near])
    hm, hp = np.concatenate(hm_all), np.concatenate(hp_all)
    return dict(amp=float(hp.max() / hm.max()), corr=float(np.corrcoef(hm, hp)[0, 1]), rms=float(np.sqrt(np.mean((hm - hp) ** 2))), max_meas=float(hm.max()))


def test_guard_metric_near_pieces_on_the_held_out_run(twin):
    m = _guard_metrics(twin, "new")
    assert m["max_meas"] > 10.0                    # the run does exercise the near-piece guard (measured 12 to 20 mm)
    assert 0.85 <= m["amp"] <= 1.20, m             # amplitude ratio predicted / measured (the old model: 0.56)
    assert m["corr"] >= 0.90, m
    assert m["rms"] <= 1.3, m                      # mm


def test_the_old_direction_gain_model_fails_the_same_thresholds(twin):
    m = _guard_metrics(twin, "old")
    assert m["amp"] < 0.80 or m["corr"] < 0.90 or m["rms"] > 1.3, m


def test_reversal_feedforward_is_stable_and_cuts_the_modelled_lag():
    """UNVALIDATED on the real arm (default OFF, not wired into the replayer): on the model itself the pre-shifted command must bring the predicted measured pose to the plan (the residual is the pan / flex / roll
    joints whose velocity term cannot be inverted), with a bounded command shift (a non-minimum-phase inverse blew up to hundreds of mm in an earlier version)."""
    from real.servo_model import reversal_feedforward
    for k in PLANS:
        d = seg(k)
        t, q, gt = d["t"], d["cmd"][:, :5], d["gc"]
        c = reversal_feedforward(t, q, gt, FIT189, 1.0)
        assert np.degrees(np.abs(c - q).max()) < 8.0                          # droop (up to 4 deg) + the stick zone (up to 2 x 1 deg)
        plain = q - tracking_lag_series(t, q, gt, FIT189)
        ff = c - tracking_lag_series(t, c, gt, FIT189)
        e0 = np.degrees(np.abs((plain - q) - (plain - q)[0]).max(0))
        e1 = np.degrees(np.abs((ff - q) - (ff - q)[0]).max(0))
        assert (e1[1:4] < 0.6 * e0[1:4]).all(), (e0.round(2), e1.round(2))


def test_long_arm_model_predicts_the_dec_10_lag():
    """#615: the long arm's servo-lag model (ik_chess.realservo, what IK_REAL_SERVO=1 runs) against the REAL Dec 10 joint log (run 20261210_092230, first 8000 ticks, with the gravity torque at each command pose
    precomputed). Before the refit the wrist flex lag was over-predicted by 70 % (rms 1.84 deg predicted vs 1.09 measured: the Dec 3 flex fit was at P 16, Dec 10 ran P 32). Per joint: the predicted rms must be within 30 %
    of the measured one and the model must track it (correlation); the error left after subtracting the prediction is no worse than the lag itself."""
    from ik_chess.realservo import ServoConfig, tracking_params
    d = np.load(Path(__file__).parent / "data" / "dec10_long_lag_092230.npz")
    t, cmd, meas, tau = (d[k].astype(float) for k in ("t", "cmd", "meas", "tau"))
    lag = tracking_lag_series(t, cmd, tau, tracking_params("ext:140,150", ServoConfig()))
    real = cmd - meas
    for j, name in enumerate(("pan", "lift", "elbow", "flex", "roll")):
        r_rms, p_rms = float(np.sqrt((real[:, j] ** 2).mean())), float(np.sqrt((lag[:, j] ** 2).mean()))
        corr = float(np.corrcoef(real[:, j], lag[:, j])[0, 1])
        gap = float(np.sqrt(((real[:, j] - lag[:, j]) ** 2).mean()))
        print(name, round(np.degrees(r_rms), 2), round(np.degrees(p_rms), 2), round(corr, 2), round(np.degrees(gap), 2))
        assert 0.7 * r_rms < p_rms < 1.3 * r_rms, (name, np.degrees(r_rms), np.degrees(p_rms))
        assert corr > 0.7, (name, corr)
        assert gap < r_rms, (name, np.degrees(gap), np.degrees(r_rms))


def test_sag_ff_off_is_bit_identical_to_the_old_servo_target(monkeypatch):
    """IK_SAG_FF=0 must restore today's behavior exactly: RealServo.target is then the old arithmetic (lag of the plan, plan minus lag, goal clamp), bit for bit; and the switch is read from the environment (long arm only)."""
    from ik_chess.realservo import RealServo, ServoConfig, sag_ff_enabled, tracking_params
    from real.servo_model import TrackingState
    monkeypatch.setenv("IK_SAG_FF", "0")
    assert not sag_ff_enabled("ext:140,150")
    monkeypatch.delenv("IK_SAG_FF")
    assert sag_ff_enabled("ext:140,150") and not sag_ff_enabled("stock")
    d = np.load(Path(__file__).parent / "data" / "dec10_long_lag_092230.npz")
    cmd, tau, t = d["cmd"].astype(float)[:1500], d["tau"].astype(float)[:1500], d["t"].astype(float)[:1500]
    rs = RealServo("ext:140,150", sag_ff=False)
    cfg = ServoConfig()
    ref, pos, lead = TrackingState(tracking_params("ext:140,150", cfg)), cmd[0].copy(), np.deg2rad(cfg.lead_deg)
    for i in range(len(t)):
        dt = 0.02
        got = rs.target(cmd[i], tau[i], dt)
        lag = ref.lag(cmd[i], tau[i], dt)
        want = cmd[i] - lag
        step = want - pos
        pos = np.clip(pos + step, pos - lead, pos + lead)
        assert np.array_equal(got, pos) and np.array_equal(rs.lag, lag), i


def test_sag_ff_lands_the_modeled_rest_pose_on_the_planned_pose():
    """With the feed-forward, the pose the model rests at (plan minus its lag) is the plan, after a move in either direction and a hold: within 0.05 deg per joint (the play state is pushed to its target)."""
    from ik_chess.realservo import RealServo
    d = np.load(Path(__file__).parent / "data" / "dec10_long_lag_092230.npz")
    tau = d["tau"].astype(float)
    q0 = np.zeros(5)
    for direction in (1.0, -1.0):
        rs = RealServo("ext:140,150", sag_ff=True)
        rs.reset(q0)
        goal = q0 + direction * np.array([0.0, 0.3, -0.4, 0.2, 0.0])
        for k in range(1, 400):
            q = q0 + (goal - q0) * min(1.0, k / 150.0)
            out = rs.target(q, tau[2000], 0.02)
        assert np.degrees(np.abs((q - rs.lag) - q).max()) < 0.05, np.degrees(rs.lag)
