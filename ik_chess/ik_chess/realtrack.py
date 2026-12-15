"""#454 / #468: replay a REAL run's commanded joint stream through the simulator's servo and compare it with what the real arm measured.

The real long arm (Jack's rig, docs/DEC3.md on jack/long-arm-bringup) logs `cmd` (commanded joints, rad) and `meas` (measured, rad) per tick in `runs/<id>/joints.jsonl`.
`replay_in_sim` feeds the same `cmd` stream, resampled to the sim's 50 Hz control tick, through `arm.Servo.tick` and returns the sim's joint stream, so that
`compare` can report per-joint error (cmd - measured, in degrees) of the real arm against the sim, and the tool-tip error (FK of cmd minus FK of measured, in mm).
A realistic sim has the same error statistics as the real arm; the stiff default sim tracks its command to a fraction of a degree.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

JOINTS = ("pan", "lift", "elbow", "flex", "roll")
DT = 0.02          # the sim's control tick (Servo hz=50)


def load_run(path):
    """-> dict(t, cmd, meas, phase): joints.jsonl of a run directory (or the file), resampled to the sim tick. Rows are zero-order-held in time, jaw included (6 columns, rad)."""
    p = Path(path)
    p = p / "joints.jsonl" if p.is_dir() else p
    rows = [json.loads(line) for line in p.read_text().splitlines() if line.strip()]
    t = np.array([r["t"] for r in rows], float)
    keep = np.concatenate([[True], np.diff(t) > 1e-6])          # duplicate timestamps (a re-read tick) collapse
    rows = [r for r, k in zip(rows, keep) if k]
    t = t[keep]
    cmd, meas = np.array([r["cmd"] for r in rows], float), np.array([r["meas"] for r in rows], float)
    grid = np.arange(t[0], t[-1], DT)
    ph = np.array([r.get("phase", "") for r in rows])
    idx = np.clip(np.searchsorted(t, grid, side="right") - 1, 0, len(t) - 1)
    interp = lambda a: np.stack([np.interp(grid, t, a[:, j]) for j in range(a.shape[1])], 1)
    return dict(t=grid, cmd=interp(cmd), meas=interp(meas), phase=ph[idx])


def replay_in_sim(cmd, arm="long", square=0.057, start=None, contacts=True):
    """Feed cmd (N, 6 rad, one row per 20 ms tick) through the sim's Servo (the CURRENT defaults of the environment: IK_SERVO etc.) -> (N, 6) simulated joints and the Servo (for FK)."""
    from .restpose import make_world
    w = make_world(arm=arm, square=square, border=0.025, two_robots=False)
    if not contacts:          # a replay of a REAL run in the sim's scene: the real arm's moves hit the sim's board / pieces / table where the real ones did not (different layout), which is not servo error
        import mujoco
        w.m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    s = w.srv
    s.set_pose(np.asarray(cmd[0] if start is None else start, float))
    out = np.empty_like(cmd)
    for i, row in enumerate(cmd):
        s.tick(row)
        out[i] = s.q()
    return out, s


def tip_error_mm(srv, cmd, other):
    """Tool-tip distance (mm) between FK(cmd) and FK(other) per row."""
    return np.array([np.linalg.norm(srv._fk_tcp(a) - srv._fk_tcp(b)) for a, b in zip(cmd, other)]) * 1000.0


def joint_stats(err_rad):
    """Per-joint (N, 5) error in rad -> dict joint -> (mean, rms, p95 abs, max abs) in degrees."""
    e = np.degrees(np.asarray(err_rad)[:, :5])
    return {n: (float(e[:, j].mean()), float(np.sqrt((e[:, j] ** 2).mean())), float(np.percentile(np.abs(e[:, j]), 95)), float(np.abs(e[:, j]).max())) for j, n in enumerate(JOINTS)}


def compare(run, sim_q, srv):
    """Real error (cmd - meas) vs sim error (cmd - sim) per joint, the per-tick gap between the sim's and the real arm's joints (sim - meas), and tip errors, all in the sim's frame."""
    cmd, meas = run["cmd"], run["meas"]
    real_err, sim_err, gap = cmd - meas, cmd - sim_q, sim_q - meas
    tip_real, tip_sim, tip_gap = tip_error_mm(srv, cmd, meas), tip_error_mm(srv, cmd, sim_q), tip_error_mm(srv, sim_q, meas)
    return dict(real=joint_stats(real_err), sim=joint_stats(sim_err), gap=joint_stats(gap),
                tip=dict(real_mean=float(tip_real.mean()), real_p95=float(np.percentile(tip_real, 95)), real_max=float(tip_real.max()),
                         sim_mean=float(tip_sim.mean()), sim_p95=float(np.percentile(tip_sim, 95)), sim_max=float(tip_sim.max()),
                         gap_mean=float(tip_gap.mean()), gap_p95=float(np.percentile(tip_gap, 95)), gap_max=float(tip_gap.max())),
                tip_series=dict(real=tip_real, sim=tip_sim, gap=tip_gap))


def load_fixture(path):
    """tests/data/real_tracking_dec3.npz (the four Dec 3 runs, resampled to the sim tick by load_run) -> {run name: dict(cmd, meas, phase)}."""
    z = np.load(path)
    names = sorted({k.rsplit("_", 1)[0] for k in z.files})
    return {n: dict(cmd=z[n + "_cmd"].astype(float), meas=z[n + "_meas"].astype(float), phase=z[n + "_phase"]) for n in names}
