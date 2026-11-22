"""Base riser (#146 / #61 / #138): raising the pan axis by DZ above the table lowers every target in the base frame by DZ.  For the 128 grasp + carry poses of the 57 mm board (pan axis 100 mm from the board)
and DZ = 0 / 35 / 55 mm of added height (the reach agent's 40 / 60 mm total base heights minus the 5.5 mm plate) this gives: the number of reachable poses at tilt <= 15 deg, the most negative shoulder_lift
(the powered limit is -55 deg since #151), the largest elbow / shoulder gravity load in % of 2.94 N.m (PLA masses, spring k 0.30 / 0.37), against the 6 deg-cap capacity (about 27 % working at P 16).
  STRUCT_PLA_MASSES=1 python riser_joint_check.py -> results/structural/riser_joint_check.json"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.argv = sys.argv[:1]
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "arms")); import kin, stability_whole as sw
from loads import urdf_for, spring_for
from common import RESULTS, STALL_NM
EXT = (140, 150); A = kin.Arm(urdf_for(EXT)); out = {}
def squares_dz(A, dz, s=57.0, d=100.0, tau_max=15.0):
    res = []; hk = 1.67 * s; nreach = 0; tot = 0
    for i in range(8):
        for j in range(8):
            for kind, z in (("grasp", 23.5 + 0.65 * hk), ("carry", 23.5 + 1.3 * hk + 15)):
                tot += 1
                pan = np.array([0.0, -(4 * s + d)]); p = np.array([(i - 3.5) * s, (j - 3.5) * s]); v = p - pan
                r = float(np.hypot(*v)); ang = float(np.arctan2(-v[0], v[1])); q = None
                for tau in sorted(np.arange(-tau_max, tau_max + 1e-9, 2.5), key=abs):
                    q = kin.solve(A, r, z - dz, tau)
                    if q is not None: break
                if q is not None:
                    res.append([ang, float(q[0]), float(q[1]), float(q[2])])
    return np.array(res), tot
for dz in (0.0, 35.0, 55.0):
    Q, tot = squares_dz(A, dz); row = dict(reachable=int(len(Q)), total=tot, lift_min_deg=round(float(np.degrees(Q[:, 1]).min()), 1), lift_max_deg=round(float(np.degrees(Q[:, 1]).max()), 1), elbow_range_deg=[round(float(np.degrees(Q[:, 2]).min()), 1), round(float(np.degrees(Q[:, 2]).max()), 1)])
    for spk, k, L0 in (("k0.30", 0.30, 70.0), ("k0.37", 0.37, 73.8)):
        arm = sw.Arm(0.06, ext=EXT); arm.spring_spec = dict(spring_for(EXT), k=k, L0=L0)
        tau = np.array([arm.eval(q)[2] for q in Q]); row[spk] = dict(pct_max=(100 * np.abs(tau).max(0) / STALL_NM).round(1).tolist())
    out[f"dz{dz:g}"] = row; print(dz, row, flush=True)
(RESULTS / "riser_joint_check.json").write_text(json.dumps(out, indent=1))
