"""How far back can the shoulder fold with the 70 mm spring, and what a non-stretch cord link in series would change (#138, #408; real-arm finding of 2026-12-03: the spring bows and pops
below servo about -20 deg).  Analysis only, no hardware.
Pin-centre distance of the kit vs the model shoulder_lift (anchors of scene._add_spring), in the model frame and in the servo frame (model = servo + 9.88 deg, calib/joint_residual_long.json
as used in docs/DEC3.md); the board poses' lift angles (how far back the squares need the shoulder to fold); and the spring force law with a cord of length c in series (the pull starts at
Lp + c; the cord goes slack and folds instead of buckling the spring): force at the lifts, peak shoulder torque over the 128 board poses, worst backward torque.
  STRUCT_PLA_MASSES=1 python spring_floor.py -> results/structural/spring_floor.json"""
import json
import sys
import numpy as np
sys.argv = ["x"]
import cases as C, kin
from common import RESULTS
from loads import State, evaluate, spring_measured, urdf_for
from spring_signfix import squares

EXT = (140, 150); RESID = 9.88
rad = np.deg2rad


def pin_mm(lift_deg):
    t = rad(lift_deg)
    x = -25.0 * np.cos(t) + 58.0 * np.sin(t); z = 58.0 * np.cos(t) + 25.0 * np.sin(t)
    return float(np.hypot(x + 110.0, z - 40.0))


out = {"pin_distance_mm": {str(d): round(pin_mm(d), 1) for d in (-60, -57, -52, -45, -40, -35, -30, -25, -20, -15, -10, -7, 0, 30, 57, 75, 100)}}
out["servo_to_model_deg"] = RESID
out["servo_frame"] = {str(s): dict(model_deg=round(s + RESID, 1), pin_mm=round(pin_mm(s + RESID), 1)) for s in (-45, -33, -22.5, -20, -17, -10, 0)}
c = C.Ctx(EXT); A = kin.Arm(urdf_for(EXT))
lifts = {}
for gap in (100.0, 113.0):
    P = squares(A, s=57.0, d=gap); L = np.array([np.rad2deg(p["q"]["shoulder_lift"]) for p in P])
    lifts[str(gap)] = dict(n=len(L), min_deg=float(L.min()), pct_below_m7=float((L < -7).mean() * 100), pct_below_m12_6=float((L < -12.6).mean() * 100), pct_below_m23=float((L < -23).mean() * 100), pct_below_m46=float((L < -46).mean() * 100))
out["board_pose_lifts_model_deg"] = lifts
poses = squares(A)
base = spring_measured(); rows = []
for cord in (0, 5, 10, 15, 20, 30):
    sp = dict(base, L0=base["L0"] + cord)                                   # cord in series: the pull starts cord mm later, the rate and the initial tension are the spring's
    tl = np.array([evaluate(c.m, c.d, State(q=p["q"], spring=True), sp)["servo_torque"]["shoulder_lift"] for p in poses])
    F = {n: float(evaluate(c.m, c.d, State(q=dict(shoulder_lift=rad(d)), spring=True), sp)["spring_force_N"]) for n, d in (("0", 0.0), ("+57", 57.0), ("+75", 75.0), ("+100 stop", 100.0))}
    back = []
    for l in range(-57, 76, 3):
        back.append(evaluate(c.m, c.d, State(q=dict(shoulder_lift=rad(l)), spring=True), sp)["servo_torque"]["shoulder_lift"])
    rows.append(dict(cord_mm=cord, pull_starts_at_pin_mm=round(base["L0"] + cord, 1), peak_abs_torque_board_Nm=float(np.abs(tl).max()), peak_pct_stall=float(np.abs(tl).max() / 2.94 * 100),
                     force_N=F, worst_backward_upright_Nm=float(min(back))))
    print(json.dumps(rows[-1]), flush=True)
out["cord_in_series"] = rows
RESULTS.mkdir(parents=True, exist_ok=True)
(RESULTS / "spring_floor.json").write_text(json.dumps(out, indent=1))
print(json.dumps({k: v for k, v in out.items() if k != "cord_in_series"}, indent=1))
