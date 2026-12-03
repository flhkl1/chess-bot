"""Long-arm joint loads against the REAL servo limits found on the team's stock arm (issues #141, #138): per joint, over the working set, the sustained gravity load as a % of
the stall torque, the position lag at P_Coefficient 16, and whether it stays inside LeRobot's max_relative_target cap (6 deg) and below the servo's overload threshold (80 %).
Facts from docs/NOV21.md (real stock SO-101, nov21 branch): STS3215 12 V stall 2.94 N.m = 100 % Present_Load; Overload_Torque 80 % then Protective_Torque 20 % (a SUSTAINED load above 80 %
drops the servo to 20 %); slow tests pass at Present_Load 10-16 % with 2.0-4.3 deg of lag; hypothesis: lag = 0.2 deg per % of load at P = 16 (5 % ~ 1 deg), the goal may lead the measured position by
at most max_relative_target = 6 deg, so a sustained load above about 30 % (0.88 N.m) cannot be held and the joint sags until the load falls.  The lag model is that hypothesis, not a measurement of the long arm.
Poses: the 128 grasp / carry poses of the 8 x 8 board (57 mm squares, pan axis 100 and 113 mm from the board) + READY, the rest pose and the far static pose; spring k 0.30 / 0.37 and the measured spring (0.335 N/mm, IT 3.1 N, pull start 73.8 mm); PLA masses
(STRUCT_PLA_MASSES=1). Dynamic add-on: the IK planner's joint acceleration limits AMAX (ik_chess/traj.py) applied to one joint at a time on top of gravity (rotor inertia 0.028 kg m2 included).
  STRUCT_PLA_MASSES=1 python joint_load_margins.py -> results/structural/joint_load_margins.json
"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.argv = sys.argv[:1]
import cases as C, kin
import stability_whole as sw
from loads import urdf_for, spring_for, spring_measured
from spring_signfix import squares
from common import RESULTS, STALL_NM

EXT = (140, 150); AMAX = np.array([40.0, 30.0, 40.0, 60.0]); NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
LAG_PER_PCT = 0.2          # deg per % of stall load at P = 16 (NOV21 hypothesis); CAP = 6 deg
A = kin.Arm(urdf_for(EXT)); out = {}
named = {"READY (lift -39)": [0, -39, 0, 0], "rest pose": [-110, 14, 87, -83]}
for spk, spec in (("k0.30", dict(spring_for(EXT), k=0.30, L0=70.0)), ("k0.37", dict(spring_for(EXT), k=0.37, L0=73.8)),
                  ("measured", spring_measured())):       # measured: the user's hang test 2026-12-02 (0.335 N/mm, IT 3.1 N, pull starts at 73.8 mm)
    arm = sw.Arm(0.06, ext=EXT); arm.spring_spec = spec
    res = {}
    nm = np.radians(list(named.values())); far = sw.far_q(EXT)[1][None]
    def stats(Q):
        tau = np.array([arm.eval(q)[2] for q in Q]); dyn = np.zeros_like(tau)
        for j in range(4):
            for sgn in (1, -1):
                e = np.zeros(4); e[j] = sgn * AMAX[j]
                dyn[:, j] = np.maximum(dyn[:, j], np.array([abs(arm.eval(q, qdd=e)[2][j]) for q in Q]))
        return dict(n_poses=int(len(Q)), static_max_Nm=np.abs(tau).max(0).round(3).tolist(), static_pct=(100 * np.abs(tau).max(0) / STALL_NM).round(1).tolist(),
                    with_amax_pct=(100 * dyn.max(0) / STALL_NM).round(1).tolist(), argmax_pose_deg=[np.degrees(Q[int(np.abs(tau[:, j]).argmax())]).round(0).tolist() for j in range(4)])
    for gap in (100.0, 113.0):
        poses = squares(A, s=57.0, d=gap)
        Q = np.array([[p["q"]["shoulder_pan"], p["q"]["shoulder_lift"], p["q"]["elbow_flex"], p["q"]["wrist_flex"]] for p in poses])
        res[f"board poses, pan axis {gap:g} mm from the board"] = stats(Q)
    res["READY + rest pose"] = stats(nm); res["far static pose (envelope)"] = stats(far)
    out[spk] = res
for spk, res in out.items():
    for g, r in res.items():
        print(spk, g[:40], "static %:", dict(zip(NAMES, r["static_pct"])), "| lag@P16 (deg):", dict(zip(NAMES, [round(LAG_PER_PCT * x, 1) for x in r["static_pct"]])), "| with AMAX %:", dict(zip(NAMES, r["with_amax_pct"])))
out["_model"] = dict(lag_deg_per_pct=LAG_PER_PCT, cap_deg=6.0, stall_Nm=STALL_NM, overload_pct=80.0, source="docs/NOV21.md (stock arm), lag model = hypothesis")
(RESULTS / "joint_load_margins.json").write_text(json.dumps(out, indent=1))
