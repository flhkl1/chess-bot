#!/usr/bin/env python3
"""Fit the long arm's sag gains (standing lag = gain * holding torque, rad per N m) on real runner logs, like ik_chess/scripts/nov21_sag_fit.py
for the stock arm, with two differences: the samples are the SLOW ones of moving runs (every joint's command under --v-max deg/s; the long
arm's first runs had few still moments), and the torque is the servo's HOLDING torque, gravity minus the passive forces: on the long arm the
measured 70 mm shoulder spring (src/robot/arms/spring_measured.json, spring_law.py) carries part of the shoulder load, and MuJoCo's qfrc_bias
(what SagModel.gravity_torque returns) leaves it out.

  python scripts/long_arm/fit_sag.py runs/20261203_195630 runs/20261203_200718 ... [--config calib/ik_real_long.json] [--write]
--write: sag_gain_rad_per_nm (+ sag_fit_camera_kg) into the config. Run with the ik-real venv, PYTHONPATH empty.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
from real import paths  # noqa: E402,F401
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402

NAMES = ("pan", "lift", "elbow", "wflex", "roll")


def holding_torque(tw, q5):
    """N m each arm joint's servo must supply to hold q5 still: gravity (qfrc_bias at zero velocity) minus passive forces (the shoulder spring)."""
    import mujoco
    m, d = tw.w.m, tw._sag_d
    rb = tw.w.meta["robots"][0]
    for a, v in zip(rb["qadr"][:5], q5):
        d.qpos[a] = v
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    dof = [int(m.jnt_dofadr[int(np.flatnonzero(m.jnt_qposadr == a)[0])]) for a in rb["qadr"][:5]]
    return np.array([d.qfrc_bias[i] - d.qfrc_passive[i] for i in dof])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--config", default=str(ROOT / "calib" / "ik_real_long.json"))
    ap.add_argument("--v-max", type=float, default=3.0, help="deg/s: a sample counts as slow when every joint's command moves slower than this")
    ap.add_argument("--fit", default="lift,elbow,wflex")
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    cfg = Config.load(a.config)
    tw = Twin(cfg, load_model(cfg.board_model))
    import mujoco
    tw._sag_d = mujoco.MjData(tw.w.m)
    tw._sag_d.qpos[:] = tw.w.d.qpos
    T, L = [], []
    for run in a.runs:
        f = Path(run) / "joints.jsonl"
        rows = [json.loads(l) for l in open(f)] if f.exists() else []
        if len(rows) < 10:                                 # a run that stopped before moving
            continue
        t = np.array([r["t"] for r in rows])
        # what the servos were really told: the runner logs `sent` when it differs from the plan (the sag feed-forward, the grasp trim); the lag is
        # sent - measured (2026-12-03: fitting plan - measured with the feed-forward on counted the feed-forward itself as lag)
        cmd = np.array([(r.get("sent") or r["cmd"])[:5] for r in rows])
        meas = np.array([r["meas"][:5] for r in rows])
        v = np.zeros_like(cmd)
        v[1:] = np.abs(np.diff(cmd, axis=0)) / np.maximum(np.diff(t)[:, None], 1e-3)
        ok = (v < np.radians(a.v_max)).all(axis=1)
        ok[:3] = False                                     # the first ticks: the arm has not been asked to move yet (zero lag by construction)
        for i in np.flatnonzero(ok):
            T.append(holding_torque(tw, meas[i]))
            L.append(cmd[i] - meas[i])
        print(f"{run}: {ok.sum()} slow samples of {len(rows)}")
    T, L = np.array(T), np.array(L)
    gains = np.zeros(5)
    for name in a.fit.split(","):
        j = NAMES.index(name)
        g = float(T[:, j] @ L[:, j] / max(T[:, j] @ T[:, j], 1e-12))
        res = L[:, j] - g * T[:, j]
        r2 = 1 - (res @ res) / max(((L[:, j] - L[:, j].mean()) ** 2).sum(), 1e-12)
        gains[j] = g
        print(f"  {name:5s} gain {g:+.4f} rad/N m   torque {T[:, j].min():+.2f}..{T[:, j].max():+.2f} N m   lag {np.degrees(L[:, j]).min():+.1f}..{np.degrees(L[:, j]).max():+.1f} deg"
              f"   residual rms {np.degrees(np.sqrt((res ** 2).mean())):.2f} deg (R2 {r2:.2f})")
    cam = float(getattr(cfg, "sag_fit_camera_kg", 0.0))
    try:                                                    # the camera mass of the model the torques were computed on (what SagModel must use)
        ids = [i for i in range(tw.w.m.nbody) if "wristmount_mass" in (mujoco.mj_id2name(tw.w.m, mujoco.mjtObj.mjOBJ_BODY, i) or "")]
        cam = float(tw.w.m.body_mass[ids[0]]) if ids else cam
    except Exception:                                       # noqa: BLE001
        pass
    print(f"  model wrist-camera mass {cam * 1000:.0f} g; gains {np.round(gains, 4).tolist()}")
    if a.write:
        d = json.loads(Path(a.config).read_text())
        d["sag_gain_rad_per_nm"] = [round(float(g), 5) for g in gains]
        d["sag_fit_camera_kg"] = round(cam, 4)
        Path(a.config).write_text(json.dumps(d, indent=1) + "\n")
        print(f"WROTE sag gains into {a.config}")


if __name__ == "__main__":
    main()
