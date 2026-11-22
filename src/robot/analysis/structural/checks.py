"""Hand checks for fasteners, servo spline, creep, fatigue and heat. Inputs are the servo stall torque and the interface geometry measured from the STLs
(horn bolt circle r = 7.2 mm from the 4 holes at (7|17, 6.6|16.8) around (12, 11.75); servo ear screw holes at x = 239.3 / 259.8 mm (+ext shift) of the upper arm).

All strengths are typical values (PLA/PLA+ and PETG datasheets), NOT measured: the physical test plan measures them on this printer's parts."""
from __future__ import annotations

import json
import math

from common import STALL_NM, STALL_NMM, MAT, RESULTS

R_BC = math.hypot(5.0, 5.15)                  # horn bolt circle radius (mm)
N_HORN = 4
PLA_BEAR = 1.5                                # bearing strength of PLA in-plane = 1.5 x tensile yield (conservative: 1.0 also reported)


def run():
    out = {}
    pla = MAT["PLA"]
    # 1. horn screws (4 on r = 7.2 mm): torque at stall and 3x the operating torque
    for tag, T in (("stall", STALL_NMM), ("operating_peak_1p63Nm", 1630.0)):
        Ft = T / (N_HORN * R_BC)
        for d, t in ((3.0, 12.0), (3.0, 6.0), (5.6, 6.0)):
            sb = Ft / (d * t)
            out[f"horn_{tag}_d{d}_t{t}"] = dict(F_per_screw_N=round(Ft, 1), bearing_MPa=round(sb, 2), SF_vs_PLA_yield=round(pla["sy_xy"] / sb, 1),
                                                SF_vs_bearing=round(PLA_BEAR * pla["sy_xy"] / sb, 1))
        # M3 steel screw in shear (A2/8.8 ~ 400 MPa shear strength): trivial
        out[f"horn_{tag}_M3_shear_SF"] = round(400.0 * math.pi * 1.5 ** 2 / Ft, 0)
    # 2. servo ear screws: reaction torque of the servo output as a couple on the ears (if the press fit carried nothing)
    spacing = 20.5; n_side = 2
    Fe = STALL_NMM / spacing / n_side
    for d, t in ((2.0, 5.0), (2.5, 6.0)):
        sb = Fe / (d * t)
        # thread engagement in PLA bore for a self-tapping M2: shear area ~ pi d L / 2, shear strength 0.5 x 0.6 yield (layer knock-down)
        L = 5.0; cap = math.pi * d * L * 0.5 * (0.6 * pla["sy_xy"] * 0.5)
        out[f"ear_screw_d{d}_t{t}"] = dict(F_N=round(Fe, 1), bearing_MPa=round(sb, 2), SF_bearing=round(pla["sy_xy"] / sb, 1), thread_pullout_capacity_N=round(cap, 0))
    # 3. servo horn / spline: the STS3215 horn is rated by Feetech for stall torque (not published as a slip limit): test item
    out["spline"] = dict(note="metal horn, 25T spline; Feetech gives no slip torque; the stall torque 2.94 N.m is the operating limit, measured in the physical test (hang a weight at 0.2 m, 1.5 kg = 2.94 N.m)")
    # 4. sustained stress / creep: PLA 1-yr creep rupture ~ 0.3-0.4 x short-term yield at 23 C, ~0.2 at 45 C: allowable sustained stress
    out["creep_allowable_MPa"] = dict(PLA_23C=round(0.35 * pla["sy_xy"], 1), PLA_45C=round(0.2 * pla["sy_xy"], 1), PETG_23C=round(0.4 * MAT["PETG"]["sy_xy"], 1))
    out["fatigue_allowable_MPa"] = dict(PLA_1e6=round(0.3 * pla["sy_xy"], 1), note="stress amplitude at 1e6 cycles ~0.3 x yield; pick-and-place cycle swings the lift torque by <= 1.2 N.m")
    # 5. M4 base screws (follower base 4 x M4 through the 12 mm plate)
    out["M4_shear_capacity_N"] = round(400.0 * math.pi * 2.0 ** 2, 0)
    return out


if __name__ == "__main__":
    o = run(); RESULTS.mkdir(parents=True, exist_ok=True); (RESULTS / "checks.json").write_text(json.dumps(o, indent=1)); print(json.dumps(o, indent=1))
