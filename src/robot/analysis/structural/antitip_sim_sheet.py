"""Free-base MuJoCo check of the PORTABLE option: one 700 x 800 x 18 mm ply sheet per robot (6.0 kg + 1.5 kg board) free-standing on the table (mu 0.3) with
4 desk-edge clamps (modelled as stiff hold-downs saturating at 500 N pull / 150 N pad friction).  Worst stall / hand samples per tipping edge and the e7-e5 move."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                          # noqa: E402
import stability_fix as sf                            # noqa: E402
import antitip_designs as dsg                         # noqa: E402
import antitip_sim_run as sr                          # noqa: E402
from antitip_freebase import FreeBase                 # noqa: E402
from antitip_data import NPZ2, EXT                    # noqa: E402

LAT = -0.10


def fb_sheet(holds, payload, servo_force=2.94, mu=0.3, dt=0.0005):
    X, Y = 0.70, 0.80; xf = -X / 2 + dsg.PAN_EDGE
    return FreeBase(EXT, payload, X=X, Y=Y, t=0.018, mass=sf.PLY18 * X * Y, pan_from_front=X / 2 - xf, pan_y=LAT, holds=[dict(h) for h in holds], mu=mu,
                    servo_force=servo_force, extra_mass=sf.BOARD_MASS, extra_xy=(xf + dsg.GAP + dsg.BOARD / 2, LAT), dt=dt)


def main():
    cases, robot, D = sf.load_cases(); Z = np.load(NPZ2, allow_pickle=True)
    sh, X, Y = dsg.sheet(robot, False, dsg.edge_pads(0.70, 0.80, 500.0, 150.0))
    holds = [dict(h, cap_pull=500.0, cap_lat=150.0) for h in dsg.edge_pads(0.70, 0.80, 500.0, 150.0)]
    sh_free, _, _ = dsg.sheet(robot, False, [])
    fol, led = sw.Arm(0.06, ext=EXT), sw.Arm(0.0, ext=EXT); out = []
    LIM = np.array([1.92, 1.745, 1.69, 1.658]) - 0.09
    for name, arm, F, M, info, pay, sfc in (("follower stall", fol, Z["fol_stall06_F"], Z["fol_stall06_M"], Z["fol_stall06_info"], 0.06, 2.94),
                                            ("leader hand 30 N", led, Z["led_hand30_F"], Z["led_hand30_M"], Z["led_hand30_info"], 0.0, 100.0)):
        ok = np.all(np.abs(info[:, :4]) <= LIM, axis=1)
        o = sh.over(0, F, M)
        for e in ("front", "rear", "left", "right"):
            i = int(np.argmax(np.where(ok, o[e], -1e9))); q = info[i, :4]; u = info[i, 4:7]; s = info[i, 7] if name == "follower stall" else 30.0
            F0, M0, _, p = arm.eval(q); Fv = 0.9 * s * u; Mv = np.cross(p - arm.O, Fv)
            Wtot = dict(F=(F0 + Fv)[None], M=(M0 + Mv)[None], info=np.zeros((1, 8)))
            qs_free = sf.assess(sh_free, [(0, Wtot)], 1.0)["free"]["tip_SF"]
            qs_T = sf.assess(sh, [(0, Wtot)], 1.0)["holds"]["req_pull_per_fastener_N"]
            row = dict(set=name, edge=e, qs_free_SF_at_lam09=float(qs_free), qs_clamp_pull_N=float(qs_T))
            for hn, hh in (("free", []), ("clamps", holds)):
                fb = fb_sheet(hh, pay, sfc); fb.reset(q); dt = fb.m.opt.timestep; ns, nr = int(2.0 / dt), int(3.0 / dt)
                lg = fb.run(ns + nr + int(0.3 / dt), lambda k: (q, np.zeros(4)), lambda k: Fv * (0.0 if k < ns else min(1.0, (k - ns) / nr)), log_every=20)
                row[f"sim_{hn}_max_lift_mm"] = float(np.max(lg["lift"])); row[f"sim_{hn}_slip_mm"] = float(np.abs(lg["disp"]).max() * 1e3)
                if hh:
                    row["sim_clamp_max_pull_N"] = float(lg["hold"][:, :, 0].max()); row["sim_clamp_max_shear_N"] = float(lg["hold"][:, :, 1].max())
            print(row, flush=True); out.append(row)
    json.dump(out, open(sr.OUT / "freebase_sheet.json", "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
