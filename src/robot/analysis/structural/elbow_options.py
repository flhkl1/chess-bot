"""Elbow options study (#141, #138, bead cb-eckd): what fixes the long arm's elbow (33 % of stall over the board poses; the 6 deg lead cap at P 16 holds ~27-31 %).

Everything uses the sim's long-arm model (+140/+150, PLA masses from masses_pla.json, 60 g payload, shoulder spring k 0.37) and the same 254 board poses as
joint_load_margins.py (128 x 2 pan-axis distances), plus READY, the rest pose and the far static pose. Options:
  gains      lag = 0.19 deg per % of stall at P 16 (team fit), scaled 16/P            -> table, no torque change
  mass       d(elbow torque)/d(mass) by body from MuJoCo inverse dynamics            -> table
  sheave     CABLE-AND-SHEAVE counterbalance: a sheave of radius R concentric with the elbow axis, fixed to the forearm; a cable from its rim runs along the upper arm to
             n parallel CREEYA springs hooked on an upper-arm post.  Cable path length = L0 + R*theta exactly, so the spring torque is R*F(theta) with
             F = F0 + n*k*R*(theta - theta_ref): nearly constant over the 136 deg elbow range (a spring hooked directly across the elbow gives a sinusoid and relieves only 3-10 pts).
  servo      STS3250 (50 kg.cm) in the elbow pocket                                  -> % of stall, lag (inference), heat (same amps)
Servo torque convention: tau_servo = tau0 + R*F (tau0 < 0 over the whole working set; the spring torque on the joint is -R*F, i.e. it opposes gravity and its force rises with theta).
The cable is internal to the arm subtree: it does not change the shoulder torque (checked in MuJoCo below: |d tau_shoulder| < 1e-3 N.m).
  STRUCT_PLA_MASSES=1 python elbow_options.py -> docs/elbow_options.json
"""
import json, os, sys
os.environ["STRUCT_PLA_MASSES"] = "1"; os.environ.setdefault("STRUCT_WRIST_CAMERA", "1")   # STRUCT_WRIST_CAMERA=0 reproduces the first (camera-less) table
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.argv = sys.argv[:1]
import numpy as np, mujoco
import common, kin, stability_whole as sw
from loads import urdf_for, spring_for
from spring_signfix import squares
from common import STALL_NM, REPO
sys.path.insert(0, str(REPO / "ik_chess/ik_chess")); import thermal                      # repo thermal model (copper loss, R_th 25 K/W assumed)

EXT = (140, 150)
K70 = 0.35            # N/mm, CREEYA 1.2x12x70: wire formula 0.33-0.37 (spec 0.30); rate of other lengths ~ K70*52/(L-18) (coil body = L - 18 mm, pitch = wire)
OUT = REPO / ("docs/elbow_options.json" if os.environ["STRUCT_WRIST_CAMERA"] == "1" else "docs/elbow_options_nocamera.json")


def make_arm(k_sh=0.37, masses=None, payload=0.06):
    arm = sw.Arm(0.06, ext=EXT); arm.spring_spec = dict(spring_for(EXT), k=k_sh, L0=70.0 if k_sh == 0.30 else 73.8)
    for b, mm in (masses or {}).items():
        arm.m.body_mass[arm.m.body(b).id] = mm
    arm.m.body_mass[arm.m.body("payload").id] = payload
    return arm


def poses():
    A = kin.Arm(urdf_for(EXT)); Q = []
    for gap in (100.0, 113.0):
        for p in squares(A, s=57.0, d=gap):
            q = p["q"]; Q.append([q["shoulder_pan"], q["shoulder_lift"], q["elbow_flex"], q["wrist_flex"]])
    far = sw.far_q(EXT)[1]
    named = [np.radians([0, -39, 0, 0]), np.radians([-110, 14, 87, -83]), far]            # READY, rest, far static
    return np.array(Q), np.vstack(named)


Qb, Qn = poses(); Q = np.vstack([Qb, Qn]); nb = len(Qb)


def taus(arm):
    return np.array([arm.eval(q)[2] for q in Q])


def pct(x):
    return 100 * np.abs(x) / STALL_NM


arm0 = make_arm(); T0 = taus(arm0); tau_e = T0[:, 2]; th = Q[:, 2]
base = dict(elbow_board_pct=float(pct(tau_e[:nb]).max()), elbow_READY_pct=float(pct(tau_e[nb])), elbow_rest_pct=float(pct(tau_e[nb + 1])), elbow_far_pct=float(pct(tau_e[nb + 2])),
            shoulder_board_pct_k037=float(pct(T0[:nb, 1]).max()), shoulder_board_pct_k030=float(pct(np.array([make_arm(0.30).eval(q)[2] for q in Q[:nb]])[:, 1]).max()), elbow_board_Nm=float(np.abs(tau_e[:nb]).max()), elbow_angle_range_deg=[float(np.degrees(th[:nb]).min()), float(np.degrees(th[:nb]).max())],
            elbow_tau_min_max_Nm=[float(tau_e[:nb].min()), float(tau_e[:nb].max())])
print("BASE", base)

# ---------------------------------------------------------------- mass sensitivities
mass0 = {b: float(arm0.m.body_mass[arm0.m.body(b).id]) for b in ("upper_arm", "lower_arm", "wrist", "gripper", "payload")}
sens = []
for body, dg in (("lower_arm", -30), ("lower_arm", -50), ("gripper", -10), ("gripper", +12.3), ("gripper", +20), ("wrist", -10), ("payload", -60), ("payload", +40)):
    if body == "payload":
        a = make_arm(payload=mass0["payload"] + dg / 1000)
    else:
        a = make_arm(masses={body: mass0[body] + dg / 1000})
    T = taus(a); sens.append(dict(body=body, dg=dg, elbow_pts=float(pct(T[:nb, 2]).max() - base["elbow_board_pct"]), shoulder_pts=float(pct(T[:nb, 1]).max() - base["shoulder_board_pct_k037"]),
                                  elbow_mNm_per_g=float((np.abs(T[:nb, 2]).max() - base["elbow_board_Nm"]) / dg * 1000)))
    print("MASS", sens[-1])

# ---------------------------------------------------------------- gains
LAG = 0.19      # deg per % of stall load at P 16 (team fit on the stock arm; extrapolated above 24 %)
gains = []
for P in (16, 24, 32):
    gains.append(dict(P=P, lag_deg_at_elbow_board=LAG * 16 / P * base["elbow_board_pct"], lag_deg_at_20pct=LAG * 16 / P * 20,
                      static_capacity_pct_at_6deg=6 * P / (LAG * 16), torque_pct=base["elbow_board_pct"]))
print("GAINS", gains)

# ---------------------------------------------------------------- sheave counterbalance
spr = lambda Lo, s=1.0: s * K70 * 52 / (Lo - 18)          # N/mm per spring of overall length Lo (mm)
thr = np.radians(np.arange(-90, 96, 5))                    # mechanical elbow range with margin (limit +-96.8)
AVAIL = 190.0                                              # mm: spring length at peak force that fits between the upper-arm post (x ~ -45) and the sheave, leaving >= 17 mm of cable


def sheave(n, Lo, R, F0, tr, s=1.0):
    """n springs of overall length Lo (mm), sheave radius R (mm), total force F0 (N) at elbow angle tr (deg); rate scale s. -> dict of results."""
    ke = s * spr(Lo); F = lambda t: F0 + n * ke * R * (t - np.radians(tr)); res = tau_e + R / 1000 * F(th); Fr = F(thr)
    return dict(n=n, Lo=Lo, R_mm=R, F0_N=F0, theta_ref_deg=tr, rate_scale=s, k_each=ke, board_pct=float(pct(res[:nb]).max()), READY_pct=float(pct(res[nb])), rest_pct=float(pct(res[nb + 1])), far_pct=float(pct(res[nb + 2])),
                F_per_spring_min=float(Fr.min() / n), F_per_spring_max=float(Fr.max() / n), L_min_mm=float(Lo + 3.8 + Fr.min() / n / ke), L_max_mm=float(Lo + 3.8 + Fr.max() / n / ke),
                F_total_board=[float(F(th[:nb]).min()), float(F(th[:nb]).max())], tau_board_Nm=[float(res[:nb].min()), float(res[:nb].max())], taut=bool(Fr.min() > 3))


cands = []
for n, Los in ((1, (60, 70, 80, 90, 100)), (2, (60, 70, 80, 90, 100)), (3, (60, 70)), (4, (60, 70))):
    for Lo in Los:
        best = None
        for R in np.arange(10, 32, 2.0):
            for tr in (-60, -30, 0, 30, 60):
                for F0 in np.arange(4, 80, 2.0):
                    d = sheave(n, Lo, R, F0, tr)
                    if not d["taut"] or d["F_per_spring_max"] > 25 or d["L_max_mm"] > AVAIL:
                        continue
                    J = max(d["board_pct"], d["READY_pct"])
                    if best is None or J < best[0]:
                        best = (J, d)
        if best:
            cands.append(best[1]); print("SHEAVE", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in best[1].items() if k in ("n", "Lo", "R_mm", "F0_N", "theta_ref_deg", "board_pct", "READY_pct", "rest_pct", "far_pct", "F_per_spring_max", "L_max_mm")})
chosen = sheave(2, 90, 18, 24, -60)
robust = [sheave(2, 90, 18, 24, -60, s) for s in (0.8, 1.0, 1.2)]
print("CHOSEN", chosen); print("ROBUST", [(r["rate_scale"], round(r["board_pct"], 1), round(r["rest_pct"], 1)) for r in robust])

# ---------------------------------------------------------------- MuJoCo cross-check of the sheave model (applied force pair, full inverse dynamics)
def check_mujoco(R=0.018, F=40.0, post_x=-0.045, zplane=-0.022):
    """Tangent force on the forearm at the sheave rim, reaction at the upper-arm post. Returns max |d tau_elbow - (+R F)| and max |d tau_shoulder| over a few poses, and dL/dtheta sign of the cable path."""
    m, d = arm0.m, arm0.d; ua = m.body("upper_arm").id; la = m.body("lower_arm").id
    E = np.array([-0.25257, -0.028]); P = np.array([post_x, -0.028 + 0.0]); errs = []; ds = []
    for i in (0, 60, 130, 200, nb + 1):
        q = Q[i]; _, _, t0, _ = arm0.eval(q)
        d.qpos[:] = 0; d.qvel[:] = 0; d.qacc[:] = 0; d.xfrc_applied[:] = 0; d.qpos[arm0.qadr] = q; mujoco.mj_kinematics(m, d); arm0._spring()
        # tangent from the post P to the circle (E, R) on the side that makes the cable lengthen with theta (the one whose force torque on the forearm is negative about +z)
        v = E - P; dist = np.linalg.norm(v); a = np.arcsin(R / dist); ang0 = np.arctan2(v[1], v[0])
        for sgn in (+1, -1):
            u = np.array([np.cos(ang0 + sgn * a), np.sin(ang0 + sgn * a)]); T = P + u * np.sqrt(dist ** 2 - R ** 2)           # tangent point in the upper-arm plane
            Fv = F * (P - T) / np.linalg.norm(P - T)                                                                          # force on the cable end at T pulls it toward P: on the sheave (forearm)
            torque_z = (T - E)[0] * Fv[1] - (T - E)[1] * Fv[0]
            if torque_z < 0:
                break
        wT = d.xpos[ua] + d.xmat[ua].reshape(3, 3) @ np.array([T[0], T[1], zplane]); wP = d.xpos[ua] + d.xmat[ua].reshape(3, 3) @ np.array([P[0], P[1], zplane])
        fw = d.xmat[ua].reshape(3, 3) @ np.array([Fv[0], Fv[1], 0.0])
        xf = d.xfrc_applied.copy()
        for b, f, p in ((la, fw, wT), (ua, -fw, wP)):
            d.xfrc_applied[b, :3] += f; d.xfrc_applied[b, 3:] += np.cross(p - d.xipos[b], f)
        mujoco.mj_inverse(m, d); qf = np.zeros(m.nv)
        for b in np.nonzero(np.any(d.xfrc_applied != 0, axis=1))[0]:
            mujoco.mj_applyFT(m, d, d.xfrc_applied[b, :3], d.xfrc_applied[b, 3:], d.xipos[b], int(b), qf)
        t1 = (d.qfrc_inverse - qf)[arm0.dof]
        errs.append(abs((t1[2] - t0[2]) - R * F)); ds.append(abs(t1[1] - t0[1]))
    return float(max(errs)), float(max(ds))


err_e, err_s = check_mujoco()
print("MUJOCO check: max |d tau_elbow - R*F| = %.4f N.m (R*F = %.3f), max |d tau_shoulder| = %.5f N.m" % (err_e, 0.018 * 40, err_s))

# ---------------------------------------------------------------- servo + heat (repo thermal model; R_th 25 K/W and R_w 1.0 ohm are ASSUMED there)
tp = thermal.ThermalParams()
def steady(tau, kt_scale=1.0, r_w=None):
    p = thermal.ThermalParams(); 
    if r_w: p.r_w = r_w
    return p.t_amb + p.r_th * p.power(tau)
heat = dict(baseline_board_Nm=base["elbow_board_Nm"], steady_C_baseline=float(steady(base["elbow_board_Nm"])),
            steady_C_sheave=float(steady(max(abs(chosen["tau_board_Nm"][0]), abs(chosen["tau_board_Nm"][1])))),
            # STS3250: datasheet Kt 11 kg.cm/A = 1.079 N.m/A, terminal R 1.2 ohm -> same amps for the same torque, copper loss R I^2 slightly HIGHER than the 1.0 ohm assumed for the STS3215
            steady_C_sts3250=float(tp.t_amb + tp.r_th * (1.2 * (tp.i_noload + base["elbow_board_Nm"] / 1.079) ** 2)))
print("HEAT", heat)
sts3250 = dict(stall_Nm=4.903, elbow_board_pct=100 * base["elbow_board_Nm"] / 4.903, lag_deg_at_P16_inferred=LAG * 100 * base["elbow_board_Nm"] / 4.903, mass_added_g=19.5,
               shoulder_add_pts=100 * 0.0195 * 9.81 * 0.2526 / STALL_NM)
print("STS3250", sts3250)

# ---------------------------------------------------------------- shoulder spring sweep (shoulder only: the elbow options do not touch it)
from loads import spring_force
shoulder = []
for k in (0.30, 0.37, 0.43, 0.45, 0.55):
    for L0 in (60.0, 63.8, 70.0, 73.8):
        a = make_arm(); a.spring_spec = dict(a.spring_spec, k=k, L0=L0); Tt = np.array([a.eval(q)[2] for q in Q])
        pk = 0.0
        for deg in range(-57, 61, 3):
            q = np.zeros(4); q[1] = np.radians(deg); a.eval(q); pk = max(pk, spring_force(a.m, a.d, a.spring_spec)[4])
        shoulder.append(dict(k=k, L0=L0, board_pct=float(pct(Tt[:nb, 1]).max()), READY_pct=float(pct(Tt[nb, 1])), rest_pct=float(pct(Tt[nb + 1, 1])), far_pct=float(pct(Tt[nb + 2, 1])), peak_force_N=float(pk),
                             tau_board_min_max=[float(Tt[:nb, 1].min()), float(Tt[:nb, 1].max())]))
        print("SHOULDER", {kk: round(v, 2) if isinstance(v, float) else v for kk, v in shoulder[-1].items() if kk != "tau_board_min_max"})
OUT.write_text(json.dumps(dict(base=base, mass=sens, gains=gains, sheave_candidates=cands, chosen=chosen, robust=robust, mujoco_check=dict(err_elbow_Nm=err_e, d_shoulder_Nm=err_s), heat=heat, sts3250=sts3250, shoulder_spring_sweep=shoulder,
                                assumptions=dict(K70=K70, lag_deg_per_pct_P16=LAG, avail_spring_len_mm=AVAIL, payload_g=60, shoulder_spring_k=0.37)), indent=1))
