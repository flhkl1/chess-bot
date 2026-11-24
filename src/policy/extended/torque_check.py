#!/usr/bin/env python3
"""Are the demos torque-feasible for the arm's STS3215 servos? Inverse dynamics along each stored sim.qpos trace.

  cd <patched vla-chess dir> && PYTHONPATH=. python <repo>/src/policy/extended/torque_check.py <dataset root> [--episodes 30] [--stall 1.91 2.94]

For every frame: qvel, qacc from (smoothed) finite differences of `sim.qpos` at the dataset's 30 fps, then MuJoCo `mj_inverse` on the SAME scene the
demos were made in (links, masses, servo armature): qfrc_inverse is the joint torque the actuators must supply. Contacts are switched OFF in the
inverse solve (with them on, mj_inverse on a replayed state returns constraint forces of 10-50 N.m that are artefacts of the replay, not the
servos' load), and the king's weight is added back as a payload at the jaws while it is lifted (J^T [0, 0, m g]). Reported per joint:
peak and 99th percentile |tau| and the share of frames above `limit` x stall (default 80%). Stall torque: 1.91 N.m (7.4 V) and 2.94 N.m (12 V).
Finite differences at 30 fps overstate fast transients a little, so read the p99, not the single peak.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd


def smooth(x, k=5):
    pad = np.pad(x, ((k // 2, k // 2), (0, 0)), mode="edge")
    ker = np.ones(k) / k
    return np.stack([np.convolve(pad[:, j], ker, mode="valid") for j in range(x.shape[1])], 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("--episodes", type=int, default=30)
    ap.add_argument("--stall", type=float, nargs=2, default=[1.91, 2.94], metavar=("V7.4", "V12"))
    ap.add_argument("--limit", type=float, default=0.8)
    ap.add_argument("--out", default=None, help="write the summary as JSON")
    a = ap.parse_args()
    import mujoco
    from chess.sim import scene
    m, meta = scene.build(cam_w=64, cam_h=36)
    d = mujoco.MjData(m)
    m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    king, grip = m.body("king").id, m.body("gripper").id
    king_adr = int(meta["king_qposadr"])
    board_top = float(m.geom("board_slab").size[2]) * 2.0
    mg = float(m.body_mass[king]) * 9.81
    jacp = np.zeros((3, m.nv))
    dofs = [int(m.jnt_dofadr[m.joint(n).id]) for n in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")]
    names = ["pan", "lift", "elbow", "wflex", "roll"]
    root = Path(a.root)
    df = pd.concat([pd.read_parquet(f, columns=["sim.qpos", "episode_index"]) for f in sorted((root / "data").rglob("*.parquet"))])
    dt = 1.0 / 30.0
    taus, stat = [], []
    for e in sorted(df["episode_index"].unique())[: a.episodes]:
        q = np.stack(df.loc[df["episode_index"] == e, "sim.qpos"].to_numpy()).astype(float)
        qd = smooth(np.gradient(q, dt, axis=0))
        qdd = smooth(np.gradient(qd, dt, axis=0))
        for t in range(len(q)):
            d.qpos[:] = q[t]
            # free joint of the king: qpos has 7 numbers there but 6 dofs; use zero velocity/acceleration for it (it is not an actuator)
            d.qvel[:] = 0.0
            d.qacc[:] = 0.0
            for j in range(m.njnt):
                if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE or m.jnt_type[j] == mujoco.mjtJoint.mjJNT_SLIDE:
                    qa, va = int(m.jnt_qposadr[j]), int(m.jnt_dofadr[j])
                    d.qvel[va], d.qacc[va] = qd[t, qa], qdd[t, qa]
            mujoco.mj_inverse(m, d)
            tau_t = np.array([d.qfrc_inverse[k] for k in dofs])
            if q[t, king_adr + 2] > board_top + 0.012:           # king lifted off the board: the jaws carry it
                mujoco.mj_kinematics(m, d)
                mujoco.mj_jac(m, d, jacp, None, d.xpos[king], grip)
                tau_t = tau_t + jacp[:, dofs].T @ np.array([0.0, 0.0, mg])
            taus.append(tau_t)
            v0, a0 = d.qvel.copy(), d.qacc.copy()                  # gravity-only (static) part: same posture at rest
            d.qvel[:], d.qacc[:] = 0.0, 0.0
            mujoco.mj_inverse(m, d)
            ts = np.array([d.qfrc_inverse[k] for k in dofs])
            if q[t, king_adr + 2] > board_top + 0.012:
                ts = ts + jacp[:, dofs].T @ np.array([0.0, 0.0, mg])
            stat.append(ts)
    tau = np.abs(np.array(taus))
    stat = np.abs(np.array(stat))
    res = {}
    print(f"{len(taus)} frames from {min(a.episodes, df['episode_index'].nunique())} episodes; limit {a.limit:.0%} of stall ({a.stall[0]} / {a.stall[1]} N.m)")
    print(f"{'joint':6} {'peak':>7} {'p99':>7} {'static p99':>11} {'>lim@7.4V':>10} {'>lim@12V':>10}")
    for i, n in enumerate(names):
        r = dict(peak=float(tau[:, i].max()), p99=float(np.percentile(tau[:, i], 99)), over74=float((tau[:, i] > a.limit * a.stall[0]).mean()),
                 over12=float((tau[:, i] > a.limit * a.stall[1]).mean()))
        res[n] = r
        r["static_p99"] = float(np.percentile(stat[:, i], 99))
        print(f"{n:6} {r['peak']:7.2f} {r['p99']:7.2f} {r['static_p99']:11.2f} {100 * r['over74']:9.1f}% {100 * r['over12']:9.1f}%")
    if a.out:
        Path(a.out).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
