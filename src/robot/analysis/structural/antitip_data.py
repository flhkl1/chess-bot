"""Load-case wrenches for the anti-tip study (issue #61) at the final long arm (+140 upper / +150 forearm), follower AND leader.
Full joint-limit grid (9x9x9x7 poses), spring on, rotor inertia, external forces only.  Extra cases on top of stability_fix.dump():
  human 30 N push/pull on the powered follower (servo-limited: min(30 N, servo stall force) in every direction),
  leader 30 N hand force and a 90 N yank peak, stall forces with the TCP anywhere above 60 mm from the pan axis (no 150 mm cut-off),
  the real operating trajectories (e7-e5 at 50 Hz, AlphaZero trace) as inverse-dynamics wrenches.
  python antitip_data.py   (single core, ~3 min)"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw          # noqa: E402
import antitip_traj as tr             # noqa: E402
from common import SCRATCH, SPRING_TAG            # noqa: E402

EXT = (140.0, 150.0)
NPZ2 = SCRATCH / f"antitip_u140_f150{SPRING_TAG}.npz"


def traj_wrench(arm, q, qd, qdd):
    F = np.zeros((len(q), 3)); M = np.zeros((len(q), 3)); T = np.zeros((len(q), 4))
    for i in range(len(q)):
        F[i], M[i], T[i], _ = arm.eval(q[i], qd[i], qdd[i])
    return F, M, T


def build():
    t0 = time.time()
    fol, led = sw.Arm(0.06, ext=EXT), sw.Arm(0.0, ext=EXT)
    Qs = sw.filter_poses(fol, sw.pose_grid((9, 9, 9, 7)))
    U = sw.sphere(162)
    D = {}
    def put(tag, W, extra=()):
        D[f"{tag}_F"], D[f"{tag}_M"], D[f"{tag}_info"] = W["F"], W["M"], W["info"]
        for k in extra:
            D[f"{tag}_{k}"] = W[k]
    sw.RMIN = 0.06                                                        # TCP can only be inside the housing / folded links below ~60 mm
    put("fol_stall06", sw.stall_data(fol, Qs, U, cap=50.0, drop_capped=False), ("cls", "tcp", "s"))
    put("fol_human30", sw.stall_data(fol, Qs, U, cap=30.0, drop_capped=False), ("cls", "tcp", "s"))
    put("led_hand30", sw.hand_data(led, Qs, U, 30.0), ("cls",))
    put("led_yank90", sw.hand_data(led, Qs, U, 90.0), ("cls",))
    sw.RMIN = 0.15
    # trajectories (both robots of the AlphaZero trace and the e7-e5 move, commanded path)
    az, _ = tr.load_az()
    for k, (q, qd, qdd) in az.items():
        D[f"az_{k}_F"], D[f"az_{k}_M"], D[f"az_{k}_T"] = traj_wrench(fol, q, qd, qdd); D[f"az_{k}_q"] = q
    e7, dt = tr.load_e7e5()
    q, qd, qdd = e7["cmd"]; D["e7e5_F"], D["e7e5_M"], D["e7e5_T"] = traj_wrench(fol, q, qd, qdd); D["e7e5_q"] = q; D["e7e5_dt"] = dt
    np.savez_compressed(NPZ2, **{k: np.asarray(v) for k, v in D.items()})
    print(f"saved {NPZ2} in {time.time()-t0:.0f} s", flush=True)


if __name__ == "__main__":
    build()
