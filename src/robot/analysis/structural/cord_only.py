"""'Cord only' question (2026-12-05): no printed part, today's bracket and upper arm, a cord of effective length c in series with the spring, base pin NOT moved.
The spring starts to pull c later (pull start Lp + c at pin distance); the slack spring is a straight rigid rod of pin-equivalent length Lp that can only hang beyond the arm pin by what the cord can reach.
Reports for c in (0, 10, 17.8): shoulder holding torque at the worst poses and its safety factors vs stall (2.94 N.m) and vs the 80 % overload threshold, spring forces at the lift stops, the pull-start lift, the
lowest lift the cord can absorb (Lp - c <= pin distance), and the clearance of the straight rigid spring (coil radius 6 mm) to the bracket and the upper arm over lift -57..-7.
  STRUCT_PLA_MASSES=1 STRUCT_SPRING=measured python cord_only.py -> results/structural/cord_only.json"""
import json, sys
import numpy as np
sys.argv = ["x"]
import cases as C, kin
import stability_whole as sw
from common import RESULTS, STALL_NM, REPO
from loads import urdf_for, spring_measured
from spring_signfix import squares
import loads
EXT = (140.0, 150.0); rad = np.deg2rad
A = kin.Arm(urdf_for((140, 150))); arm = sw.Arm(0.06, ext=EXT)
poses = squares(A); Q = np.array([[p["q"]["shoulder_pan"], p["q"]["shoulder_lift"], p["q"]["elbow_flex"], p["q"]["wrist_flex"]] for p in poses])
rfar, far = sw.far_q(EXT)
grid = [np.array([0.0, rad(l), rad(e), rad(w)]) for l in range(-7, 76, 8) for e in range(-100, 81, 20) for w in range(-95, 96, 30)]
def pin_mm(deg):
    t = rad(deg); x = -25.0 * np.cos(t) + 58.0 * np.sin(t); z = 58.0 * np.cos(t) + 25.0 * np.sin(t); return float(np.hypot(x + 110.0, z - 40.0))
base = spring_measured(); out = {}
for c in (0.0, 10.0, 17.8):
    arm.spring_spec = dict(base, L0=base["L0"] + c)
    tb = np.array([arm.eval(q)[2][1] for q in Q]); tf = float(arm.eval(far)[2][1]); tg = np.array([arm.eval(q)[2][1] for q in grid])
    F = {}
    for n, d in (("+57", 57.0), ("+75", 75.0), ("+100 stop", 100.0)):
        L = pin_mm(d); F[n] = round(max(0.0, base["IT"] + base["k"] * (L - base["L0"] - c)) if L > base["L0"] + c else 0.0, 1)
    pull_lift = next(d / 10.0 for d in range(-570, 1000) if pin_mm(d / 10.0) >= base["L0"] + c)
    absorb = next(d / 10.0 for d in range(-570, 1000) if pin_mm(d / 10.0) >= base["L0"] - c)
    worst = float(max(np.abs(tb).max(), abs(tf), np.abs(tg).max()))
    out[f"c={c}"] = dict(pull_starts_at_pin_mm=round(base["L0"] + c, 1), pull_starts_at_lift_deg=pull_lift, lowest_lift_the_cord_absorbs_deg=absorb, forces_N=F,
                         board_pose_peak_Nm=float(np.abs(tb).max()), far_static_Nm=abs(tf), grid_worst_Nm=float(np.abs(tg).max()), worst_Nm=worst,
                         SF_stall=round(STALL_NM / worst, 2), SF_overload80=round(0.8 * STALL_NM / worst, 2), shoulder_pct_stall=round(100 * worst / STALL_NM, 1))
    print(c, json.dumps(out[f"c={c}"]), flush=True)
# clearance of the straight rigid spring to the bracket and the upper arm (old meshes)
import trimesh
KIT = REPO / "hardware/so101_extended_print/stl/springs/world/"
br = trimesh.load(KIT / "Rotation_Pitch_SO101_springpost_world.stl"); ua = trimesh.load(KIT / "Upper_arm_SO101_plus140_spring_world.stl")
AX = np.array([69.2, -18.3, 116.6]); BASE = np.array([-40.8, -18.3, 156.6]); ARM0 = np.array([44.2, -18.3, 174.6])
def rot(P, th):
    P = np.array(P, float); d = P - AX; c_, s = np.cos(th), np.sin(th); o = P.copy(); o[:, 0] = AX[0] + d[:, 0] * c_ + d[:, 2] * s; o[:, 2] = AX[2] - d[:, 0] * s + d[:, 2] * c_; return o
def dist(m, P):
    pq = trimesh.proximity.ProximityQuery(m); res = []
    for i in range(0, len(P), 120):
        res.append(-pq.signed_distance(P[i:i + 120]))
    return np.concatenate(res)
rows = []
for deg in (-57, -50, -40, -30, -20, -10, -7):
    th = np.radians(deg); ap = rot([ARM0], th)[0]; v = ap - BASE; d0 = np.linalg.norm(v); u = v / d0
    end = BASE + u * max(73.8, d0)                                     # the rigid spring: straight, pin-equivalent length 73.8 from the base pin (beyond the arm pin when slack)
    t = np.linspace(0, 1, 60); P = BASE + (end - BASE) * t[:, None]; L = np.linalg.norm(end - BASE); keep = (t * L > 14)
    d_br = dist(br, P[keep]); ua_t = trimesh.Trimesh(rot(ua.vertices, th), ua.faces, process=False); d_ua = dist(ua_t, P[keep])
    rows.append(dict(lift=deg, pin_mm=round(d0, 1), overshoot_beyond_arm_pin_mm=round(max(0.0, 73.8 - d0), 1), coil_clear_to_bracket_mm=round(float(d_br.min()) - 6, 1), coil_clear_to_arm_mm=round(float(d_ua.min()) - 6, 1),
                     end_point_xyz=np.round(end, 1).tolist()))
    print(rows[-1], flush=True)
out["rigid_spring_clearance"] = rows
(RESULTS / "cord_only.json").write_text(json.dumps(out, indent=1))
