"""#314: how the sag-compensation residual depends on the wrist-camera mass in the twin. For each camera mass: refit the lift / elbow gains on the fit run (as nov21_sag_fit.py does),
then report the tip-height residual (the test's metric, mm) on the fit run and on the held-out run, plus the gains fitted on BOTH runs.
usage: sag_camera_mass_scan.py   (needs runs/20261121_134027 and runs/20261121_134416)"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src"))
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.session import DRY, Session  # noqa: E402
from nov21_sag_fit import load, static  # noqa: E402  (same folder)

FIT, HELD = "20261121_134027", "20261121_134416"


def gains(sag, runs):
    tau, err = [], []
    for r in runs:
        t, cmd, meas = load(r); ok = static(t, cmd)
        tau += [sag.fit_gravity_torque(m) for m in meas[ok]]; err += list((cmd - meas)[ok])
    tau, err = np.array(tau), np.array(err); g = np.zeros(5)
    for j in (1, 2):
        g[j] = float((tau[:, j] * err[:, j]).sum() / (tau[:, j] ** 2).sum())
    return g


def resid(tw, sag, run):
    t, cmd, meas = load(run); ok = static(t, cmd)
    dz = 1000 * np.array([tw.tcp_of(m)[2] - tw.tcp_of(c)[2] for m, c in zip(meas[ok], cmd[ok])])
    pred = 1000 * np.array([tw.tcp_of(c - sag.lag(c))[2] - tw.tcp_of(c)[2] for c in cmd[ok]])
    return float(np.abs(dz - pred).max()), float(dz.mean()), float(pred.mean())


if __name__ == "__main__":
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json")); cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json"); cfg.board_model = str(ROOT / "calib" / "board_model.json")
    s = Session(cfg, load_model(cfg.board_model), DRY, out=lambda *a, **k: None); tw = s.twin; sag = tw.sag
    import mujoco
    bid = [i for i in range(sag.m.nbody) if "wristmount_mass" in (mujoco.mj_id2name(sag.m, mujoco.mjtObj.mjOBJ_BODY, i) or "")]
    assert bid, "no wristmount_mass body in the twin"
    b = bid[0]; m0 = float(sag.m.body_mass[b]); print("camera body mass in the twin (g):", round(1000 * m0, 1))  # the lag model's camera mass is sag.fit_camera_kg, scanned below
    out = []
    for mc in (0.0, 0.005, 0.010, 0.020, 0.035, 0.050):
        sag.fit_camera_kg = mc; sag._fit = None
        g = gains(sag, [FIT]); sag.gain = g
        rf, mf, pf = resid(tw, sag, FIT); rh, mh, ph = resid(tw, sag, HELD)
        gb = gains(sag, [FIT, HELD]); sag.gain = gb; rbf = resid(tw, sag, FIT)[0]; rbh = resid(tw, sag, HELD)[0]
        row = dict(camera_g=1000 * mc, gain_lift=g[1], gain_elbow=g[2], fit_run_resid=rf, held_resid=rh, held_pred_mean=ph, held_meas_mean=mh, both_gain_lift=gb[1], both_gain_elbow=gb[2], both_fit_resid=rbf, both_held_resid=rbh)
        out.append(row); print({k: round(v, 4) for k, v in row.items()}, flush=True)
    json.dump(out, open(sys.argv[1] if len(sys.argv) > 1 else "sag_camera_mass_scan.json", "w"), indent=1)
