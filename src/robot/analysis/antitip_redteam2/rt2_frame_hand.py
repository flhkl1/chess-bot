"""Brick-free hand calcs for the capture frame lips / wall / lug and the lip-gap tilt.  Loads from frame_loads.json (SF already applied).  -> results/antitip_redteam2/frame_hand.json"""
import json, numpy as np
from pathlib import Path
RES = Path(__file__).resolve().parents[4] / "results" / "antitip_redteam2"
L = json.load(open(RES / "frame_loads.json"))
T, A_, TW, LEN = 3.0, 4.9, 5.0, 67.0       # lip thickness, load lever from the wall face (contact 2.8..7 mm), wall thickness, contact path length per lip (17 rear + 50 side)
mats = {"PLA": dict(inplane=45.0, tens=15.0, shear=9.0), "ASA": dict(inplane=40.0, tens=12.0, shear=7.0)}
out = {"assumptions": dict(lip_t=T, lever_a=A_, wall=TW, contact_len_per_lip=LEN, note="layer strengths include the 50% knock-down used in docs/STRUCTURAL_VERIFICATION.md; ASA numbers assumed 0.8x"), "cases": {}}
for env in ("working set", "envelope"):
    for nm, r in L["results"][env].items():
        if nm in ("e7-e5 trace", "AlphaZero trace"): continue
        for dist, P in (("LP spread", r["one_lip_max_LP_N"]), ("rigid-tilt spread", r["one_lip_max_rigid_N"])):
            for kc, kn in (("uniform", 1.0), ("peak x3", 3.0)):
                q = P / LEN * kn
                sig_b = 6 * q * A_ / T ** 2                    # in-layer bending of the 3 mm lip (cantilever, per mm)
                tau = 1.5 * q / T
                sig_zz = q / TW + 6 * q * (A_ + TW / 2) / TW ** 2 * 0.5   # wall tension across layers: direct + half of the eccentric moment taken by wall bending (other half by plate bearing)
                row = {}
                for m, c in mats.items():
                    row[m] = dict(lip_bending_SF=round(c["inplane"] / sig_b, 2), lip_shear_SF=round(c["shear"] * 2 / tau, 2),
                                  wall_layer_SF=round(1 / np.hypot(sig_zz / c["tens"], tau / c["shear"]), 2), wall_layer_SF_K2=round(1 / (2 * np.hypot(sig_zz / c["tens"], tau / c["shear"])), 2))
                out["cases"][f"{env} | {nm} | {dist} | {kc}"] = dict(one_lip_N=round(P), q_N_per_mm=round(q, 2), lip_sigma_MPa=round(sig_b, 1), wall_sigma_zz_MPa=round(sig_zz, 1), **row)
# lug: bolt pull -> floor punching of the 5 mm counterbore floor (cylinder o10.5), plywood washer pull-through (assumed 1.1 kN for o15 washer in 12 mm birch)
lug = {}
for env in ("working set", "envelope"):
    mx = max(r["bolt_pull_max_rigid_N"] for r in L["results"][env].values())
    lug[env] = dict(bolt_pull_N=round(mx), floor_punch_capacity_N={m: round(c["shear"] * np.pi * 10.5 * 5.0) for m, c in mats.items()}, plywood_washer_capacity_N_assumed=1100)
out["lug"] = lug
# lip-gap tilt: the base must lift 0.3 mm (gap) before a lip carries load; tilt about the front edge (lever ~67 mm) and the side edge (lever ~80 mm)
out["lip_gap_tilt"] = {f"gap {g} mm": dict(tilt_mrad_front=round(g / 67 * 1e3, 1), tcp_shift_mm_at_0p65m=round(g / 67 * 650, 1), tcp_shift_mm_side=round(g / 80 * 650, 1)) for g in (0.1, 0.3, 0.5, 0.7)}
json.dump(out, open(RES / "frame_hand.json", "w"), indent=1)
for k, v in out["cases"].items():
    if "stall" in k or "rest" in k: print(k, v["one_lip_N"], "N q", v["q_N_per_mm"], "sig", v["lip_sigma_MPa"], "PLA", v["PLA"])
print(out["lug"]); print(out["lip_gap_tilt"])
