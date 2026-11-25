"""Fit the sag gain per joint (standing lag = gain * gravity torque) on the team's hover log, then check the predicted tip height against the measured one at the hover squares.
usage: nov21_sag_fit.py FIT_RUN [CHECK_RUN ...]   (runs/<dir>/joints.jsonl: cmd / meas in rad, 25 Hz)"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.sag import SagModel  # noqa: E402
from real.session import DRY, Session  # noqa: E402


def load(run):
    rows = [json.loads(l) for l in open(ROOT / "runs" / run / "joints.jsonl")]
    t = np.array([r["t"] for r in rows])
    return t, np.array([r["cmd"][:5] for r in rows]), np.array([r["meas"][:5] for r in rows])


def static(t, cmd, win=8, v_max=np.radians(0.8)):
    """Samples where every joint's command has been (nearly) still for `win` ticks: the standing lag, no velocity lag."""
    ok = np.zeros(len(t), bool)
    for i in range(win, len(t)):
        ok[i] = np.abs(cmd[i] - cmd[i - win]).max() < v_max * (t[i] - t[i - win])
    return ok


if __name__ == "__main__":
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None)
    tw = s.twin
    sag = SagModel(tw)
    t, cmd, meas = load(sys.argv[1])
    ok = static(t, cmd)
    print(f"{sys.argv[1]}: {ok.sum()} static samples of {len(t)}")
    tau = np.array([sag.fit_gravity_torque(m) for m in meas[ok]])
    err = (cmd - meas)[ok]
    gain = np.zeros(5)
    for j in (1, 2, 3):
        gain[j] = float((tau[:, j] * err[:, j]).sum() / (tau[:, j] ** 2).sum())
        r = err[:, j] - gain[j] * tau[:, j]
        if j == 3:
            print(f"  wflex  fitted gain {np.degrees(gain[j]):.1f} deg per N m is ill-conditioned (its gravity torque is ~0.05 N m): NOT used, gain 0")
            gain[j] = 0.0
            continue
        print(f"  {['pan','lift','elbow','wflex','roll'][j]:6s} gain {np.degrees(gain[j]):6.2f} deg per N m  (stiffness {1 / abs(gain[j]) if gain[j] else 0:6.2f} N m/rad)  rms lag {np.degrees(np.sqrt((err[:, j] ** 2).mean())):.2f} -> residual {np.degrees(np.sqrt((r ** 2).mean())):.2f} deg")
    sag.gain = gain
    print("GAIN_RAD_PER_NM", json.dumps(gain.tolist()))
    for run in sys.argv[1:]:
        t, cmd, meas = load(run)
        ok = static(t, cmd)
        tip_meas = np.array([tw.tcp_of(m) for m in meas[ok]])
        tip_cmd = np.array([tw.tcp_of(c) for c in cmd[ok]])
        tip_pred = np.array([tw.tcp_of(c - sag.lag(c)) for c in cmd[ok]])            # where the sagged tip should be: the command minus its predicted lag
        # compensated command: command at the planned pose  c  becomes c + lag(c); its tip should settle on FK(c)
        dz_unc = 1000 * (tip_meas[:, 2] - tip_cmd[:, 2])
        dz_pred = 1000 * (tip_pred[:, 2] - tip_cmd[:, 2])
        res = dz_unc - dz_pred
        print(f"{run}: tip height error vs the plan (measured FK - planned FK), mm: mean {dz_unc.mean():.1f} min {dz_unc.min():.1f} max {dz_unc.max():.1f}; predicted mean {dz_pred.mean():.1f}; residual after compensation rms {np.sqrt((res ** 2).mean()):.1f} max {np.abs(res).max():.1f}")
        dxy = 1000 * np.linalg.norm(tip_meas[:, :2] - tip_cmd[:, :2], axis=1)
        dxy_p = 1000 * np.linalg.norm(tip_pred[:, :2] - tip_cmd[:, :2], axis=1)
        print(f"   sideways: measured {dxy.mean():.1f} mm mean, predicted {dxy_p.mean():.1f}")

        # three cases on every checked run, per axis (mm): compensation off / full / height-only. d = FK(measured) - FK(planned) at the static samples.
        d_meas = tip_meas - tip_cmd
        d_pred = tip_pred - tip_cmd
        # the real sag (d_meas) acts on any command; the correction is what the model removes: full removes d_pred, height-only removes only the z part of d_pred (the horizontal part stays)
        def axes(res, c):
            base = np.array([tw.tcp_of(x)[:2] for x in c])
            rr = base / np.linalg.norm(base, axis=1, keepdims=True)
            radial = (res[:, :2] * rr).sum(1)
            tang = res[:, 0] * -rr[:, 1] + res[:, 1] * rr[:, 0]
            return 1000 * radial, 1000 * tang, 1000 * res[:, 2]
        off_r = axes(d_meas, cmd[ok])
        full_r = axes(d_meas - d_pred, cmd[ok])
        hz = d_pred.copy(); hz[:, :2] = 0.0
        ho_r = axes(d_meas - hz, cmd[ok])
        for nm, (r_, t_, z_) in (("off", off_r), ("full", full_r), ("height-only", ho_r)):
            worst = max(np.abs(r_).max(), np.abs(t_).max(), np.abs(z_).max())
            print(f"   {run} {nm:12s} height mean {z_.mean():6.1f} max|.| {np.abs(z_).max():4.1f} | radial mean {r_.mean():5.1f} max|.| {np.abs(r_).max():4.1f} | tangential max|.| {np.abs(t_).max():4.1f} mm | worst axis {worst:4.1f}")
