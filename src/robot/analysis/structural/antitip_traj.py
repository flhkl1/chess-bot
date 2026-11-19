"""Actual operating trajectories (issue #61): the IK agent's torque-feasible e7-e5 move and the AlphaZero-vs-Stockfish trace, as joint paths (pan, lift,
elbow, wrist) with velocities / accelerations by finite differences, ready for stability_whole.Arm.eval (inverse dynamics, spring on, rotor inertia).
  python antitip_traj.py --record-e7e5      (needs the ik-chess worktree; writes scratch/traj_e7e5.npz)
"""
from __future__ import annotations

import pickle
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import SCRATCH                                    # noqa: E402

IK = Path("/home/andrew/berkeley/cs180/final_project/chess-bot-ik/ik_chess")
AZ = Path("/tmp/claude-1000/-home-andrew-berkeley-cs180-final-project/93ebb4cf-780a-4c32-a40b-8d5f6888dcbc/scratchpad/azgame/hq.trace.npz")
AZ_DT = 0.08          # s per frame: calibrated so that the peak joint speeds equal the planner VMAX [3.0, 2.2, 2.6, 3.4] (Recorder every=4 control ticks of 50 Hz)


def derivatives(q, dt):
    """q (n,4) -> qd, qdd by Savitzky-Golay (window 7, order 3): a real servo follows the smoothed command."""
    from scipy.signal import savgol_filter
    qs = savgol_filter(q, 7, 3, axis=0)
    qd = savgol_filter(q, 7, 3, deriv=1, delta=dt, axis=0); qdd = savgol_filter(q, 7, 3, deriv=2, delta=dt, axis=0)
    return qs, qd, qdd


def load_az():
    sys.path.insert(0, str(IK)); z = np.load(AZ); meta = pickle.loads(z["meta"].tobytes()); q = z["q"].astype(float)
    out = {}
    for k, adr in enumerate(((0, 1, 2, 3), (6, 7, 8, 9))):
        out[f"robot{k}"] = derivatives(q[:, list(adr)], AZ_DT)
    return out, meta


def record_e7e5(arm="ext:140,150"):
    sys.path.insert(0, str(IK))
    import chess
    from ik_chess.arm import Servo
    from ik_chess.geometry import default_square, layout_for
    from ik_chess.metrics import MotionStats
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    Servo.TORQUE_LIMITED = True
    L = layout_for(default_square(arm), arm, border=0.025)
    w = SimWorld(L, seed=3, arm=arm); w.reset_arms()
    ms = MotionStats(w.srv); mo = Skills(w); p = Player(w, mo, "oracle"); b = chess.Board(); b.push_san("e4"); p.reset(b)
    p.play(b, chess.Move.from_uci("e7e5"))
    np.savez(SCRATCH / "traj_e7e5.npz", t=np.array(ms.t), qc=np.array(ms.qc), qm=np.array(ms.qm), dt=w.srv.dt)
    print("recorded", len(ms.t), "ticks, dt", w.srv.dt)


def load_e7e5():
    z = np.load(SCRATCH / "traj_e7e5.npz"); dt = float(z["dt"])
    return {"cmd": derivatives(z["qc"][:, :4], dt), "meas": derivatives(z["qm"][:, :4], dt)}, dt


if __name__ == "__main__":
    if "--record-e7e5" in sys.argv:
        record_e7e5()
    else:
        tr, meta = load_az()
        for k, (q, qd, qdd) in tr.items():
            print(k, "peak |qd|", np.abs(qd).max(0).round(2), "peak |qdd|", np.abs(qdd).max(0).round(1))
