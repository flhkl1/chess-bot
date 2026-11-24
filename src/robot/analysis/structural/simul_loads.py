"""Base wrench of the three SO-101 variants on a moving carriage (docs/SIMUL_RAIL.md, section 5; issue #202).
For stock (0/0), extended (+50/+50, rabhishek100 Extended) and long (+140/+150): MuJoCo inverse dynamics (stability_whole.Arm, the same model and conventions as the anti-tip study, PR #121).
Wrench of the arm on its base about the pan-axis point O (world frame, x = arm direction at pan 0, z up). Cases:
  static            full joint grid, spring on (long only), payload = heaviest piece (ASSUMED 100 g: weighted FIDE king; the anti-tip study used 60 g)
  swing             every sign corner of the planner's joint acceleration limits AMAX (ik_chess traj.py) at qd = 0, plus every sign corner of VMAX at qdd = 0 (centripetal)
  carriage          static pose plus the inertial force of a carriage acceleration a along +-x / +-y (arm mass at its centre of mass): a = 0.5, 1, 2, 5 m/s^2 (5 = e-stop)
  blocked / human   TCP against a rigid obstacle at servo stall (cap 50 N) / human push (30 N), as in the anti-tip study
"working set" = TCP at most 250 mm above the base plane (software rule of docs/ANTI_TIP.md); "envelope" = anywhere.
  python simul_loads.py OUT.json [--grid 7,7,7,5]     (single core, a few minutes; run through dibs)
"""
from __future__ import annotations

import argparse
import itertools
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                      # noqa: E402
from loads import SPRING                          # noqa: E402

VARIANTS = {"stock": (0.0, 0.0), "extended": (50.0, 50.0), "long": (140.0, 150.0)}
PAYLOAD = 0.100
WORK_Z = 0.25
G = 9.81


def stats(F, M, tcp=None, z_o=0.0):
    Mh = np.hypot(M[:, 0], M[:, 1]); Fh = np.hypot(F[:, 0], F[:, 1])
    i = int(np.argmax(Mh)); j = int(np.argmax(Fh))
    out = dict(n=int(len(F)), Mh_max=round(float(Mh[i]), 2), Mz_max=round(float(np.abs(M[:, 2]).max()), 2), Fh_max=round(float(Fh[j]), 1),
               Fz_min=round(float(F[:, 2].min()), 1), Fz_max=round(float(F[:, 2].max()), 1), F_at_Mh=np.round(F[i], 1).tolist(), M_at_Mh=np.round(M[i], 2).tolist())
    if tcp is not None:
        out["tcp_r_at_Mh_mm"] = round(float(np.hypot(*(tcp[i][:2]))) * 1000)
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--grid", default="7,7,7,5"); ap.add_argument("--variants", default="stock,extended,long")
    a = ap.parse_args()
    grid = tuple(int(x) for x in a.grid.split(","))
    res = {}
    for name in a.variants.split(","):
        ext = VARIANTS[name]
        fol = sw.Arm(PAYLOAD, ext=ext)
        if sum(ext) < 250:                                                  # only the long arm has the shoulder spring
            fol.spring_spec = dict(SPRING, k=0.0)
        Q = sw.filter_poses(fol, sw.pose_grid(grid))
        m = fol.m
        mass = float(m.body_subtreemass[fol.sh])
        rec = dict(ext=ext, payload_kg=PAYLOAD, arm_mass_kg=round(mass, 3), n_poses=int(len(Q)))
        Fs, Ms, T, C, Z = [], [], [], [], []
        for q in Q:
            F, M, _, p = fol.eval(q)
            Fs.append(F); Ms.append(M); T.append(p - fol.O); C.append(fol.d.subtree_com[fol.sh].copy() - fol.O); Z.append(p[2])
        Fs, Ms, T, C, Z = map(np.array, (Fs, Ms, T, C, Z))
        work = Z <= WORK_Z
        rec["static_envelope"] = stats(Fs, Ms, T); rec["static_work"] = stats(Fs[work], Ms[work], T[work])
        rec["com_height_max_mm"] = round(float(C[:, 2].max()) * 1000); rec["tcp_reach_max_mm"] = round(float(np.hypot(T[:, 0], T[:, 1]).max()) * 1000)
        # swing
        Fw, Mw, Tw = [], [], []
        sgn = np.array(list(itertools.product((-1, 1), repeat=4)), float)
        for q in Q:
            fol.eval(q)
            p = fol.d.site_xpos[fol.sid].copy()
            if p[2] > WORK_Z:
                continue
            for s in sgn:
                F, M, _, _ = fol.eval(q, qdd=s * sw.AMAX); Fw.append(F); Mw.append(M); Tw.append(p - fol.O)
                F, M, _, _ = fol.eval(q, qd=s * sw.VMAX); Fw.append(F); Mw.append(M); Tw.append(p - fol.O)
        rec["swing_work"] = stats(np.array(Fw), np.array(Mw), np.array(Tw))
        # carriage acceleration on top of the static pose
        rec["carriage"] = {}
        for acc in (0.5, 1.0, 2.0, 5.0):
            worst = None
            for ex in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)):
                Fe = -mass * acc * np.array(ex, float)
                Fx = Fs + Fe; Mx = Ms + np.cross(C, Fe)
                st = stats(Fx[work], Mx[work])
                if worst is None or st["Mh_max"] > worst["Mh_max"]:
                    worst = st
            rec["carriage"][str(acc)] = worst
        # stall and human push
        U = sw.sphere(162); sw.RMIN = 0.06
        for tag, cap in (("blocked", 50.0), ("human30", 30.0)):
            W = sw.stall_data(fol, Q, U, cap=cap, drop_capped=False)
            w = W["tcp"][:, 2] <= WORK_Z
            rec[tag + "_envelope"] = stats(W["F"], W["M"]); rec[tag + "_work"] = stats(W["F"][w], W["M"][w])
        res[name] = rec
        print(name, json.dumps({k: (v["Mh_max"] if isinstance(v, dict) and "Mh_max" in v else None) for k, v in rec.items()}), flush=True)
    Path(a.out).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
