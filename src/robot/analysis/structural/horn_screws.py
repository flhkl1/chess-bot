"""Pan-horn screws of the springpost shoulder bracket with only 2 of the 4 top screws (#427, #61, #71).
Wrench of the arm on the pan horn plane (F, M about O = pan axis, stability_whole.Arm, PLA masses, wrist camera, MEASURED spring): static grid, IK-limit and stall-bound accelerations,
blocked-TCP stall (50 N cap), human 30 N push.  The shoulder spring is INTERNAL to everything above the horn (both anchors are on the bracket and the upper arm), so it must not change this
wrench: checked here with spring on/off.  Screw model: rigid bracket plate on the horn face of radius RC (line contact at the compression edge, the unilateral support), screws in tension only,
rigid-plate rotation (tension proportional to the lever from the pivot), torque and in-plane force shared by the screws as shear.  Hole pattern from the STL (stl/springs/world/Rotation_Pitch_
SO101_springpost_world.stl): 4 holes at (34|44, +-5) mm, centre (39, 0) = the pan axis; the strut/body blocks access from above to the two at x = 34, so the two left are at (+5, +-5) mm
(front pair, 10 mm apart).  Worst orientation of the moment over 360 deg (the pan angle turns the arm against the screws).
  STRUCT_PLA_MASSES=1 STRUCT_SPRING=measured python horn_screws.py -> results/structural/horn_screws.json"""
import json
import sys
import numpy as np
sys.argv = sys.argv[:1]
import stability_whole as sw
import stability_fix as sf
from common import RESULTS, STALL_NM

EXT = (140.0, 150.0)
LAYOUTS = {"4 screws (+-5, +-5)": np.array([[-5, -5], [-5, 5], [5, -5], [5, 5]]) / 1000.0,
           "2 screws, front pair (+5, +-5)": np.array([[5, -5], [5, 5]]) / 1000.0}
PHI = np.deg2rad(np.arange(0, 360, 5))
FUNC_SUSTAINED_N, FUNC_TRANSIENT_N = 120.0, 300.0      # ASSUMED pull-through of a 5.5 mm M3 head on a 6.8 mm PLA plate (8 / 20 MPa on 15 mm2): NOT measured


def screw_loads(F, M, pos, rc):
    """F, M: (n,3) wrench of the arm on the base about O (N, N.m).  -> per sample: max tension (N), max shear (N), for the worst moment direction."""
    Mh = np.hypot(M[:, 0], M[:, 1]); N = np.maximum(-F[:, 2], 0.0)           # compressive axial force on the horn (arm weight pushes down: F_z < 0)
    Tmax = np.zeros(len(F))
    for ph in PHI:
        u = np.array([np.cos(ph), np.sin(ph)])
        d = pos @ u + rc                                                     # lever of each screw from the pivot line on the compression side (-rc u)
        d = np.where(d > 0, d, 0.0)
        dem = np.maximum(Mh - N * rc, 0.0)
        den = (d ** 2).sum()
        Tmax = np.maximum(Tmax, np.where(dem <= 0, 0.0, np.inf if den == 0 else dem / max(den, 1e-30) * d.max()))      # inf = no screw on the lifting side: the bracket rocks off the horn
    n = len(pos); r = np.hypot(pos[:, 0], pos[:, 1])
    Ft = np.abs(M[:, 2])[:, None] / (r.sum()) ; Fs = np.hypot(F[:, 0], F[:, 1])[:, None] / n        # tangential (torque couple over the screws) + in-plane force share
    S = (Ft + Fs).max(axis=1)                                                # worst alignment, all screws loaded alike (upper bound)
    return Tmax, S


def main():
    fol = sw.Arm(0.06, ext=EXT)
    Qs = sw.filter_poses(fol, sw.pose_grid((9, 9, 9, 7))); Qd = sw.filter_poses(fol, sw.pose_grid((7, 7, 7, 5))); U = sw.sphere(162)
    rfar, far = sw.far_q(EXT); Q1 = np.vstack([Qs, far])
    out = {}
    # 1: the spring is internal
    sub = Q1[::97]
    Fa, Ma = sw.static_data(fol, sub, spring=True)["F"], sw.static_data(fol, sub, spring=True)["M"]
    Fb, Mb = sw.static_data(fol, sub, spring=False)["F"], sw.static_data(fol, sub, spring=False)["M"]
    out["spring_on_vs_off_max_diff"] = dict(F_N=float(np.abs(Fa - Fb).max()), M_Nm=float(np.abs(Ma - Mb).max()), n=int(len(sub)), max_spring_to_check=True)
    sets = {}
    sd = sw.static_data(fol, Q1); sets["static, full joint grid"] = (sd["F"], sd["M"])
    cmd, ach, stl, st = sw.dynamic_data(fol, Qd)
    sets["IK-limit acceleration"] = (ach["F"], ach["M"]); sets["stall-bound acceleration"] = (stl["F"], stl["M"])
    sw.RMIN = 0.06
    W = sw.stall_data(fol, Qs, U, cap=50.0, drop_capped=False); sets["blocked TCP at stall (50 N cap), envelope"] = (W["F"], W["M"])
    W = sw.stall_data(fol, Qs, U, cap=30.0, drop_capped=False); sets["human 30 N push, envelope"] = (W["F"], W["M"])
    rows = []
    for name, (F, M) in sets.items():
        r = dict(case=name, n=int(len(F)), Mh_max_Nm=float(np.hypot(M[:, 0], M[:, 1]).max()), Mz_max_Nm=float(np.abs(M[:, 2]).max()), Fxy_max_N=float(np.hypot(F[:, 0], F[:, 1]).max()),
                 N_min_N=float(np.maximum(-F[:, 2], 0).min()), N_max_N=float(np.maximum(-F[:, 2], 0).max()))
        for lay, pos in LAYOUTS.items():
            for rc in (0.0, 0.005, 0.0075, 0.010, 0.0125):
                T, S = screw_loads(F, M, pos, rc)
                r[f"{lay} | rc {rc * 1000:.0f} mm | max tension N / max shear N"] = [float(T.max()), float(S.max())]
        rows.append(r)
        print(json.dumps(r), flush=True)
    # pan stall torque: 2.94 N.m on the screws (Mz at the stall of the pan servo, the largest torque the servo can apply)
    out["pan_stall_shear_per_screw_N"] = {lay: float(STALL_NM / np.hypot(pos[:, 0], pos[:, 1]).sum()) for lay, pos in LAYOUTS.items()}
    out["rows"] = rows; out["assumed_pullthrough_N"] = dict(sustained=FUNC_SUSTAINED_N, transient=FUNC_TRANSIENT_N)
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "horn_screws.json").write_text(json.dumps(out, indent=1))
    print(json.dumps({k: v for k, v in out.items() if k != "rows"}))


if __name__ == "__main__":
    main()
