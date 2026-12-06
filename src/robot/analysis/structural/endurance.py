"""Endurance numbers for an unattended run of the long arm (1000 games), #439 / #138: servo holding torque and heat, spring-boss sustained load, horn-screw cyclic tension.
Inputs: the 128 grasp/carry poses of the 57 mm board at 100 mm (spring_signfix.squares; the 27.25 mm nov21 board has the same arm but nearer squares), PLA masses + wrist camera + MEASURED spring;
the parked poses of arm.LONG_REST_Q and of Jack's runner (-90, -4, 72, -75).  Static torque only (the runner's speed caps are 12 deg/s: accelerations are small); P/D do not change the static torque.
  STRUCT_PLA_MASSES=1 STRUCT_SPRING=measured python endurance.py -> results/structural/endurance.json"""
import importlib.util
import json
import sys
from pathlib import Path
import numpy as np
sys.argv = ["x"]
import cases as C, kin
import stability_whole as sw
from common import RESULTS, STALL_NM, REPO
from loads import urdf_for, spring_measured
from spring_signfix import squares

EXT = (140.0, 150.0)
spec = importlib.util.spec_from_file_location("thermal", REPO / "ik_chess/ik_chess/thermal.py"); TH = importlib.util.module_from_spec(spec); sys.modules["thermal"] = TH; spec.loader.exec_module(TH)

A = kin.Arm(urdf_for((140, 150))); arm = sw.Arm(0.06, ext=EXT)
poses = squares(A)
Q = np.array([[p["q"]["shoulder_pan"], p["q"]["shoulder_lift"], p["q"]["elbow_flex"], p["q"]["wrist_flex"]] for p in poses])
rad = np.deg2rad
out = {"n_poses": len(Q)}
tau = np.zeros((len(Q), 4)); F = np.zeros((len(Q), 3)); M = np.zeros((len(Q), 3))
for i, q in enumerate(Q):
    F[i], M[i], tau[i], _ = arm.eval(q)
frac = np.abs(tau) / STALL_NM
names = ("pan", "shoulder_lift", "elbow_flex", "wrist_flex")
out["board_pose_torque_frac_of_stall"] = {n: dict(mean=float(frac[:, j].mean()), rms=float(np.sqrt((frac[:, j] ** 2).mean())), p90=float(np.percentile(frac[:, j], 90)), max=float(frac[:, j].max())) for j, n in enumerate(names)}
park = {"LONG_REST_Q (lift -52, elbow 83, wrist -90)": [0, -0.9077, 1.45, -1.5707], "Jack's runner park (-90, -4, 72, -75)": list(rad([-90, -4, 72, -75])),
        "stock-like fold (lift -30, elbow 90, wrist -70)": list(rad([0, -30, 90, -70])), "READY (lift -39)": [0, rad(-39), 0, 0]}
out["park_torque_frac_of_stall"] = {}
for n, q in park.items():
    t = np.abs(arm.eval(np.array(q))[2]) / STALL_NM
    out["park_torque_frac_of_stall"][n] = dict(zip(names, [round(float(x), 3) for x in t]))
# spring boss: force over the board poses (the play zone) from the sim's tendon geometry
sp = spring_measured()
import loads
Fs = []
for q in Q:
    arm.eval(q); Fs.append(loads.spring_force(arm.m, arm.d, sp)[4])
Fs = np.array(Fs)
out["spring_force_N_over_board_poses"] = dict(mean=float(Fs.mean()), median=float(np.median(Fs)), p90=float(np.percentile(Fs, 90)), max=float(Fs.max()))
# arm ear boss allowable sustained force for SF 3 (spring_pin_check model: bearing = F (1 + a/s) / (D c), creep fraction f(T) x 17.5 MPa)
Dm, Cc, L, a0 = 5.3, 2.0, 9.5, 2.3; s_ = L - Cc; a_ = a0 + Cc / 2
k_b = (1 + a_ / s_) / (Dm * Cc)
out["ear_boss_allowable_sustained_N_for_SF3"] = {f"{T} C": round(17.5 * f / (3 * k_b), 1) for T, f in ((23, 0.35), (38, 0.24), (45, 0.20))}
# horn screws: forward moment lifts the rear edge; 2 front screws (+5, +-5) vs 4; support radius assumed 10 mm
Mh = np.hypot(M[:, 0], M[:, 1]); Nc = np.maximum(-F[:, 2], 0)
def T_u(pos_x, rc):
    d = np.array(pos_x) * -1 + rc            # lever of each screw from the pivot, rear lift (u = -x)
    d = np.where(d > 0, d, 0.0)
    dem = np.maximum(Mh - Nc * rc, 0.0)
    return np.where(dem <= 0, 0.0, np.where((d ** 2).sum() == 0, np.inf, dem / max((d ** 2).sum(), 1e-30) * d.max()))
out["horn_screw_tension_N"] = {}
for rc in (0.008, 0.010, 0.012):
    t2 = T_u([0.005, 0.005], rc); t4 = T_u([-0.005, -0.005, 0.005, 0.005], rc)
    out["horn_screw_tension_N"][f"rc {rc * 1000:g} mm"] = {"2 front screws": dict(mean=float(t2.mean()), p90=float(np.percentile(t2, 90)), max=float(t2.max())),
                                                         "4 screws": dict(mean=float(t4.mean()), p90=float(np.percentile(t4, 90)), max=float(t4.max()))}
out["Mh_Nm_over_board_poses"] = dict(mean=float(Mh.mean()), p90=float(np.percentile(Mh, 90)), max=float(Mh.max()))
# thermal: first-order model of ik_chess/thermal.py with its (assumed) parameters, sensitivity to R_th
res = {}
for rth in (15.0, 25.0, 40.0):
    p = TH.ThermalParams(r_th=rth)
    row = {}
    for n, f_ in (("elbow", frac[:, 2]), ("shoulder", frac[:, 1])):
        trms = float(np.sqrt((f_ ** 2).mean())) * STALL_NM
        row[f"{n}: steady T at the board-pose rms torque (C)"] = round(float(p.t_amb + p.r_th * p.power(trms)), 1)
        row[f"{n}: steady T at the worst board pose (C)"] = round(float(p.t_amb + p.r_th * p.power(f_.max() * STALL_NM)), 1)
    for pn, fr in out["park_torque_frac_of_stall"].items():
        for jn, key in (("elbow", "elbow_flex"), ("shoulder", "shoulder_lift")):
            row[f"{pn} | {jn} held: steady T (C)"] = round(float(p.t_amb + p.r_th * p.power(fr[key] * STALL_NM)), 1)
    row["tau_th_min"] = round(p.tau_th / 60.0, 1)
    res[f"R_th {rth:g} K/W"] = row
out["thermal_steady_state_at_25C_ambient"] = res
RESULTS.mkdir(parents=True, exist_ok=True)
(RESULTS / "endurance.json").write_text(json.dumps(out, indent=1))
print(json.dumps(out, indent=1))
