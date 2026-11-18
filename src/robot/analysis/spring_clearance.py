#!/usr/bin/env python3
"""(1) Clearance of the spring's base hook point (and the arm eye) from the arm geometry vs shoulder_lift, to size the printed pin; (2) effect of the real spring's
rate/free length (the Amazon assortment is only known to be ~0.24-0.38 N/mm at 70-100 mm free length).   python spring_clearance.py --out results/arm_long"""
import argparse, json, sys
from pathlib import Path
import numpy as np
import mujoco

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "arms"))
import spring_validate as SV  # noqa: E402

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_long"); ap.add_argument("--arm", default="long"); a = ap.parse_args()
    SV.ARM = a.arm; SV.ARM_URDF = SV.ARMS / f"so101_{a.arm}.urdf"
    mP = SV.model(True, 0.06, probe=True); dP = mujoco.MjData(mP)
    probe = [g for g in range(mP.ngeom) if mP.geom_group[g] == 5][0]
    arm_g = [g for g in range(mP.ngeom) if (mP.geom_contype[g] != 0 or mP.geom_conaffinity[g] != 0 or mP.geom_group[g] == 3) and g != probe]
    fromto = np.zeros(6); res = {"base_hook_clearance_mm": {}}
    shapes = [(-np.pi / 2, 0.0), (0.0, 0.0), (np.pi / 2, 0.0), (-1.0, 1.2), (-0.41, 1.66), (0.6, 0.9), (-1.5, 0.5), (-1.2, 1.5)]
    for q1d in (-65, -60, -57, -55, -50, -45, -40, -20, 0, 20, 40, 60, 70):
        worst = 1e9; who = None
        for q2, q3 in shapes:
            SV.set_q(mP, dP, 0.0, np.deg2rad(q1d), q2, q3)
            dP.mocap_pos[0] = dP.site_xpos[mP.site("spring_base").id]; mujoco.mj_forward(mP, dP)
            for g in arm_g:
                d = mujoco.mj_geomDistance(mP, dP, probe, g, 0.1, fromto)
                if d < worst:
                    worst = d; who = (mP.body(mP.geom_bodyid[g]).name, round(float(np.rad2deg(q2)), 0))
        res["base_hook_clearance_mm"][str(q1d)] = dict(min=round(worst * 1000, 1), at=who)
        print(q1d, round(worst * 1000, 1), who, flush=True)
    # spring variants: rate N/mm, free length mm
    var = {}
    for k, l0 in ((0.302, 70), (0.38, 70), (0.31, 80), (0.27, 90), (0.24, 100)):
        SV.K = k * 1000; SV.L0 = l0 / 1000
        mF = SV.model(True, 0.06); mN = SV.model(False, 0.06); dF, dN = mujoco.MjData(mF), mujoco.MjData(mN)
        P = SV.working_poses(); tf, tn, F = [], [], []
        for r, z, q1, q2, q3 in P:
            SV.set_q(mF, dF, 0.0, q1, q2, q3); SV.set_q(mN, dN, 0.0, q1, q2, q3); tf.append(SV.hold_torque(mF, dF)); tn.append(SV.hold_torque(mN, dN)); F.append(SV.K * max(float(dF.ten_length[0]) - SV.L0, 0))
        var[f"{k} N/mm @ {l0} mm"] = dict(peak_without=float(np.abs(tn).max()), peak_with=float(np.abs(tf).max()), mean_cancel=float(1 - np.abs(tf).mean() / np.abs(tn).mean()), F_max_working=float(max(F)))
        print(k, l0, {x: round(y, 2) for x, y in var[f"{k} N/mm @ {l0} mm"].items()}, flush=True)
    res["spring_variants"] = var
    Path(a.out).mkdir(parents=True, exist_ok=True); (Path(a.out) / "spring_clearance.json").write_text(json.dumps(res, indent=1))

if __name__ == "__main__":
    main()
