"""Old (k 0.302 N/mm, 70 mm, no initial tension) vs MEASURED spring (0.335 N/mm, 3.1 N, pull starts at 73.8 mm; src/robot/arms/spring_measured.json, user's hang test 2026-12-02)
on the long (+140/+150) arm: peak static shoulder torque over the 128 grasp/carry poses of the 57 mm board, worst backward (most negative) shoulder torque upright and folded,
spring force and holding torques at the planned rest pose (arm.LONG_REST_Q) and at the earlier centred rest pose, force at the lift stops and over the working range.
  STRUCT_PLA_MASSES=1 python spring_measured_loads.py   -> results/structural/spring_measured_loads.json"""
import json
import sys
import numpy as np
sys.argv = ["x"]
import cases as C, kin
from common import RESULTS
from loads import SPRING, State, evaluate, spring_for, spring_measured, urdf_for
from spring_signfix import squares

EXT = (140, 150)
c = C.Ctx(EXT); A = kin.Arm(urdf_for(EXT)); poses = squares(A)
LAWS = {"old (0.302 N/mm, L0 70, IT 0)": spring_for(EXT), "measured (0.335 N/mm, Lp 73.8, IT 3.1)": spring_measured()}
jr = c.m.jnt_range[c.m.joint("shoulder_lift").id]
rad = np.deg2rad
POSES = {"planned rest pose (arm.LONG_REST_Q: lift -52, elbow 83, wrist -90)": dict(shoulder_lift=-0.9077, elbow_flex=1.45, wrist_flex=-1.5707),
         "earlier centred rest pose q=[-110,14,87,-83]": dict(shoulder_pan=rad(-110), shoulder_lift=rad(14), elbow_flex=rad(87), wrist_flex=rad(-83)),
         "READY (lift -39)": dict(shoulder_lift=rad(-39))}
out = dict(lift_range_deg=[float(np.rad2deg(x)) for x in jr], n_poses=len(poses))


def tau(q, sp):
    return evaluate(c.m, c.d, State(q=q, spring=True), sp)


for name, sp in LAWS.items():
    r = {}
    ev = [tau(p["q"], sp) for p in poses]
    t = np.array([o["servo_torque"]["shoulder_lift"] for o in ev])
    r["board_poses"] = dict(peak_abs_Nm=float(np.abs(t).max()), tau_min=float(t.min()), tau_max=float(t.max()), n_neg=int((t < 0).sum()), n_pos=int((t > 0).sum()), n_small=int((np.abs(t) < 0.15).sum()),
                            peak_spring_N=float(max(o["spring_force_N"] for o in ev)), peak_spring_lift_deg=float(np.rad2deg(poses[int(np.argmax([o["spring_force_N"] for o in ev]))]["q"]["shoulder_lift"])))
    lifts = np.arange(-57, 76, 1.0)
    for fam, base in (("upright (elbow 0, wrist 0)", {}), ("folded (elbow +87, wrist -83)", dict(elbow_flex=rad(87), wrist_flex=rad(-83)))):
        ts = np.array([tau(dict(base, shoulder_lift=rad(l)), sp)["servo_torque"]["shoulder_lift"] for l in lifts])
        r["backward_" + fam] = dict(min_Nm=float(ts.min()), at_lift_deg=float(lifts[ts.argmin()]), max_Nm=float(ts.max()), at_lift_max_deg=float(lifts[ts.argmax()]))
    # worst backward over elbow x wrist x lift grid
    best = (0.0, None)
    for l in range(-57, 76, 6):
        for e in range(-100, 101, 20):
            for w in range(-95, 96, 20):
                v = tau(dict(shoulder_lift=rad(l), elbow_flex=rad(e), wrist_flex=rad(w)), sp)["servo_torque"]["shoulder_lift"]
                if v < best[0]:
                    best = (float(v), (l, e, w))
    r["backward_grid_min"] = dict(Nm=best[0], lift_elbow_wrist_deg=best[1])
    r["poses"] = {}
    for n, q in POSES.items():
        o = tau(q, sp)
        r["poses"][n] = dict(spring_N=o["spring_force_N"], spring_len_mm=o["spring_len_mm"], shoulder_Nm=o["servo_torque"]["shoulder_lift"], elbow_Nm=o["servo_torque"]["elbow_flex"])
    F = {}
    for n, deg in (("lift range lower end", np.rad2deg(jr[0])), ("lift -57 (post)", -57.0), ("lift 0", 0.0), ("lift +60", 60.0), ("planning upper +75", 75.0), ("lift range upper end (hard stop)", np.rad2deg(jr[1]))):
        o = tau(dict(shoulder_lift=rad(deg)), sp)
        F[n] = dict(lift_deg=float(deg), spring_N=o["spring_force_N"], len_mm=o["spring_len_mm"])
    r["forces"] = F
    fs = [tau(dict(shoulder_lift=rad(l)), sp)["spring_force_N"] for l in np.arange(-57, 76, 1.0)]
    r["working_peak_N_lift_-57_to_75"] = float(max(fs))
    out[name] = r
    print(name, json.dumps(r, indent=1), flush=True)
RESULTS.mkdir(parents=True, exist_ok=True)
(RESULTS / "spring_measured_loads.json").write_text(json.dumps(out, indent=1))
