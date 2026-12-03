"""Anti-tip margins of the DEFAULT hold-down (two C-clamps on the base's rear side ears, printed shoes, cork-rubber mat) with PLA link masses (issue #61, #136).

Inputs (generated with STRUCT_PLA_MASSES=1 by `stability_fix.py --dump` and `antitip_data.py`, both through dibs):
  the wrench of the arm on its base about the pan axis O (F, M) for: static (full joint grid), the e7-e5 and AlphaZero trajectories (inverse dynamics), IK-limit and
  stall-bound accelerations, blocked-TCP stall, human 30 N push (servo-limited), plus two dynamic fault cases simulated here: POWER-OFF FALL (all servos unpowered) and
  OVERLOAD-PROTECTION SAG (the loaded joints drop to Protective_Torque 20 % of 2.94 N.m, #141).
Model (same as c_clamp_check.py): rigid base tipping about the extreme point P of its outline opposite to the lifting side; the tipping moment about the axis through P is
T = (M + (O - P) x F) . a ; the two clamps on the rear side ears (pad centres at the ear flat, x = +-51 mm, z = 24 mm of the base frame) share it as F_i = T d_i / sum d_j^2 (d_i = lever
from P, equal contact stiffness, unilateral); a clamp can only push, so the hold at an ear is its preload times the shoe's ear share 0.71.  Sliding: mu x (2 P_clamp - F_z + base weight)
against the horizontal force.  The base's own weight and the plate are neglected in the tipping balance (conservative).
Margin = capacity / demand; targets (user, #61): operating cases SF >= 2, fault cases SF >= 1.5.
  python antitip_clamp_margins.py -> results/structural/antitip_clamp_margins.json + printed table   (the simulation part is light; run through dibs anyway)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                      # noqa: E402
import stability_fix as sf                        # noqa: E402
from antitip_data import NPZ2, EXT                # noqa: E402
from common import RESULTS, STALL_NM, SPRING_TAG              # noqa: E402

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "hardware/so101_extended_print/tools")); _a = sys.argv; sys.argv = sys.argv[:1]
import build_base_frame as BF                     # noqa: E402
sys.argv = _a
import trimesh                                    # noqa: E402

G = 9.81
WORK_Z = 0.25
SHARE = 0.71                                      # fraction of the clamp force that reaches the ear (shoe geometry, docs/ANTI_TIP.md)
P_CLAMP_KGF = 80.0                                # default clamp force target
EARS = [(-51.0, 24.0), (51.0, 24.0)]              # base frame (x across, z along): ear flat under the shoe seat
PAN = (0.0, 45.2)
BASE_W = 0.147 * G
MU = (0.3, 0.5)                                   # base on table: bare PLA (pessimistic) and cork-rubber mat
base = trimesh.load(BF.BASE)
OUTLINE = np.array(BF.base_outline(base).exterior.coords) / 1000.0         # (x across, z along) in m
# sheet frame: X forward (along the arm at pan = 0, = base z - 45.2 mm), Y across (= base x), origin at the pan axis
OUT_S = np.c_[OUTLINE[:, 1] - PAN[1] / 1000.0, OUTLINE[:, 0]]                      # (X forward, Y across) in m
EARS_S = np.array([[(z - PAN[1]) / 1000.0, x / 1000.0] for x, z in EARS])
DIRS = np.deg2rad(np.arange(0, 360, 5))


def demand(F, M, zO, O_xy=(0.0, 0.0)):
    """Max over samples and directions of the clamp force needed (N) and the per-sample worst direction; F, M: (n, 3) arm-on-base wrench about O (sheet frame)."""
    O = np.array([O_xy[0], O_xy[1], zO]); worst = np.zeros(len(F)); free_tip = np.zeros(len(F), bool)
    for th in DIRS:
        n = np.array([np.cos(th), np.sin(th)]); P = OUT_S[np.argmax(OUT_S @ n)]
        a = np.cross([0, 0, 1.0], [n[0], n[1], 0.0])
        r = O - np.array([P[0], P[1], 0.0])
        T = ((M + np.cross(r, F)) @ a)                              # tipping moment about the edge through P (positive: lifts the -n side)
        d = np.maximum((P - EARS_S) @ n, 0.0)                       # lever of each clamp (lifting side only)
        k = float((d ** 2).sum())
        if k < 1e-12:
            free_tip |= T > 0; continue
        Fi = np.maximum(T, 0.0)[:, None] * d[None, :] / k
        worst = np.maximum(worst, Fi.max(1))
    return worst, free_tip


def slide_sf(F, mu, p_clamp_n):
    Fh = np.hypot(F[:, 0], F[:, 1]); N = 2 * p_clamp_n - F[:, 2] + BASE_W
    return mu * np.maximum(N, 0.0) / np.maximum(Fh, 1e-9)


def table(name, F, M, zO, target, mask=None):
    if mask is not None:
        F, M = F[mask], M[mask]
    w, ft = demand(F, M, zO); i = int(np.argmax(w)); Fr = float(w[i])
    pc = P_CLAMP_KGF * 9.81
    row = dict(case=name, n=int(len(F)), target_sf=target, demand_ear_N=round(Fr, 1), free_tip_samples=int(ft.sum()),
               sf_tip_at_80kgf=round(SHARE * pc / max(Fr, 1e-9), 2), sf_tip_at_86kgf=round(SHARE * 86.0 * 9.81 / max(Fr, 1e-9), 2), preload_for_target_kgf=round(target * Fr / SHARE / 9.81, 1))
    for mu in MU:
        s = slide_sf(F, mu, pc); row[f"sf_slide_mu{mu}"] = round(float(s.min()), 2)
    row["worst_wrench"] = dict(F=np.round(F[i], 1).tolist(), M=np.round(M[i], 1).tolist())
    return row


def fall_case(arm, q0, cap_nm, friction_nm, t_end=1.5, dt=0.002, tag=""):
    """Forward dynamics of the arm (servos off, or the joints held at most cap_nm), the spring on, joint friction friction_nm; returns the peak base wrench until a link reaches the table."""
    m = arm.m; m.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_LIMIT); m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
    for k in arm.dof:
        m.dof_frictionloss[k] = friction_nm
    d = mujoco.MjData(m); d.qpos[arm.qadr] = q0
    mujoco.mj_forward(m, d)
    F0, M0, tau0, _ = arm.eval(q0)                                    # servo torque needed to hold q0
    hold = np.clip(tau0, -cap_nm, cap_nm) if cap_nm > 0 else np.zeros(4)
    best = dict(Fh=0.0, Mt=0.0, t=0.0); seq = []; t = 0.0
    while t < t_end:
        d.qfrc_applied[:] = 0; d.qfrc_applied[arm.dof] = hold
        d.xfrc_applied[:] = 0
        Fs, pa, pb, _, _ = sw.spring_force(m, d, arm.spring_spec)
        for b, f, p in ((m.body(sw.SPRING["arm_body"]).id, Fs, pa), (m.body(sw.SPRING["base_body"]).id, -Fs, pb)):
            d.xfrc_applied[b, :3] = f; d.xfrc_applied[b, 3:] = np.cross(p - d.xipos[b], f)
        mujoco.mj_step(m, d, 1); t += dt
        mujoco.mj_forward(m, d)
        q, qd, qdd = d.qpos[arm.qadr].copy(), d.qvel[arm.dof].copy(), d.qacc[arm.dof].copy()
        if min(float(d.xpos[m.body(b).id][2]) for b in arm.names) < 0.012 or float(d.site_xpos[arm.sid][2]) < 0.005:
            break
        F, M, _, _ = arm.eval(q, qd, qdd); seq.append((F, M))
    m.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
    return (np.array([s[0] for s in seq]), np.array([s[1] for s in seq]), t) if seq else (np.zeros((1, 3)), np.zeros((1, 3)), 0.0)


def stall_sets():
    """Blocked-TCP stall (cap 50 N) and human 30 N push sets of antitip_data.build(), regenerated here with the current masses (the recorded e7-e5 / AlphaZero trajectories of
    antitip_data.py need the IK agent's recordings, which are gone from the scratch directory: the operating cases are covered by the static grid and the IK-limit / stall-bound
    acceleration sets of stability_fix.dump instead)."""
    fol = sw.Arm(0.06, ext=EXT); Qs = sw.filter_poses(fol, sw.pose_grid((9, 9, 9, 7))); U = sw.sphere(162); Z = {}
    sw.RMIN = 0.06
    for tag, cap in (("fol_stall06", 50.0), ("fol_human30", 30.0)):
        W = sw.stall_data(fol, Qs, U, cap=cap, drop_capped=False)
        Z[tag + "_F"], Z[tag + "_M"], Z[tag + "_tcp"] = W["F"], W["M"], W["tcp"]
    return Z


def main():
    D = np.load(sf.NPZ, allow_pickle=True)
    Z = np.load(NPZ2, allow_pickle=True) if NPZ2.exists() else stall_sets()
    import os
    RISER = float(os.environ.get("RISER_MM", "0")) / 1000.0                 # base riser between the plate and the base (#146 / #61): the arm is raised by this height above the tipping edge, the footprint is unchanged (conservative: a wider riser would help)
    zO = float(D["zO"]) + RISER; rows = []
    g = lambda Dd, t: (Dd[t + "_F"], Dd[t + "_M"])
    # static grid: working set = TCP height <= WORK_Z (extra columns hold the TCP for the static set)
    Fs, Ms = g(D, "fol_static"); info = D["fol_static_info"]
    rows.append(table("static, full joint grid (envelope, spring on)", Fs, Ms, zO, 2.0))
    if "e7e5_F" in getattr(Z, "files", Z):
        rows.append(table("e7-e5 trajectory (inverse dynamics)", *g(Z, "e7e5"), zO, 2.0))
        rows.append(table("AlphaZero trace (inverse dynamics)", *g(Z, "az_robot0"), zO, 2.0))
    for tag, nm, tg in (("fol_dyn_ach", "IK-limit acceleration (servo-torque achievable)", 2.0), ("fol_dyn_stall", "stall-bound acceleration", 2.0)):
        rows.append(table(nm, *g(D, tag), zO, tg))
    for tag, nm, tg in (("fol_stall06", "blocked TCP / stall (fault)", 1.5), ("fol_human30", "human 30 N push or pull (servo-limited)", 2.0)):
        F, M = g(Z, tag); tcp = Z[tag + "_tcp"]
        rows.append(table(nm + " [envelope: any TCP height]", F, M, zO, tg))
        rows.append(table(nm + f" [working set: TCP <= {WORK_Z} m above the board = <= {WORK_Z - RISER:.2f} m above the raised base]", F, M, zO, tg, mask=tcp[:, 2] <= WORK_Z - RISER))
    # dynamic faults
    arm = sw.Arm(0.06, ext=EXT)
    poses = {"far reach": sw.far_q(EXT)[1], "READY (lift -39)": np.array([0, np.radians(-39), 0, 0]), "rest pose": np.radians([-110.0, 14.0, 87.0, -83.0])}
    for pn, q0 in poses.items():
        for fr in (0.0, 0.15):
            F, M, t = fall_case(arm, q0, 0.0, fr)
            rows.append(table(f"POWER-OFF fall from {pn}, joint friction {fr} N.m (until a link reaches the table at t = {t:.2f} s; the impact itself is not modelled)", F, M, zO, 1.5))
        F, M, t = fall_case(arm, q0, 0.2 * STALL_NM, 0.0)
        rows.append(table(f"OVERLOAD-PROTECTION SAG from {pn}: joints held at 20 % of stall = {0.2 * STALL_NM:.2f} N.m (until the table at t = {t:.2f} s; #141)", F, M, zO, 1.5))
    out = dict(model="rigid base, two ear clamps, share %.2f, P_clamp %.0f kgf, riser %.0f mm" % (SHARE, P_CLAMP_KGF, RISER * 1000), rows=rows)
    (RESULTS / (f"antitip_clamp_margins{SPRING_TAG}.json" if RISER == 0 else f"antitip_clamp_margins{SPRING_TAG}_riser{RISER * 1000:.0f}.json")).write_text(json.dumps(out, indent=1))
    print(f"{'case':110s} {'n':>6s} {'dem N':>7s} {'SF tip':>7s} {'kgf for target':>14s} {'slide .3':>8s} {'slide .5':>8s} {'SF@86':>6s}")
    for r in rows:
        print(f"{r['case'][:110]:110s} {r['n']:6d} {r['demand_ear_N']:7.1f} {r['sf_tip_at_80kgf']:7.2f} {r['preload_for_target_kgf']:14.1f} {r['sf_slide_mu0.3']:8.2f} {r['sf_slide_mu0.5']:8.2f} {r['sf_tip_at_86kgf']:6.2f}  free-tip {r['free_tip_samples']}")


if __name__ == "__main__":
    main()
