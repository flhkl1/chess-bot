"""Quick check (issue #61): two C-clamps on the stock base, SO-101 style, with the long arm.  Rigid base tipping about its outline edge (same model as clamp_hybrid_check.py);
a C-clamp pad can only PUSH DOWN (it cannot hold the ear if the ear lifts away from the pad), so the hold-down force at an ear is limited to the clamp's preload P:
required P_i >= SF x F_i(M, direction).  Placements (pad centres, base frame x, z; pan axis (0, 45.2); the rotating bracket sweeps r < 50.7 mm above 18.6 mm, so pad centres need r >= 64):
  A  both clamps at the rear side ears (+-52, 24)  (= both on the same table edge, or one on each side edge: same mechanics)
  B  both clamps on ONE side (52, 12) and (52, 34)
  C  clamps over the printed locator ring: the ring is not connected to the base, so no uplift is held (F capacity 0)
Sliding: friction mu (base on plate / table, pad or cork) x (2 P + weight) vs the horizontal force.  Crushing: P / pad area vs an assumed allowable for a printed base top (15% gyroid, 1 mm top skin).
  python c_clamp_check.py -> results/structural/c_clamp_check.json"""
import json, pathlib, sys
import numpy as np
REPO = pathlib.Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "hardware/so101_extended_print/tools")); sys.argv = sys.argv[:1]
import build_base_frame as BF
base = __import__("trimesh").load(BF.BASE); O = BF.base_outline(base); outline = np.array(O.exterior.coords)
PL = {"A both at the rear side ears": [(-52.0, 24.0), (52.0, 24.0)], "B both on one side": [(52.0, 12.0), (52.0, 34.0)]}
out = {}
for pn, CL in PL.items():
    r = [float(np.hypot(c[0], c[1] - 45.2)) for c in CL]
    for name, M, Fh in (("working 9.5 N.m + 150 N", 9.5, 150.0), ("envelope 29.2 N.m + 300 N", 29.2, 300.0)):
        worst = None
        for th in np.deg2rad(np.arange(0, 360, 5)):
            n = np.array([np.cos(th), np.sin(th)]); piv = (outline @ n).min(); d = np.array([(np.array(c) @ n - piv) for c in CL]) / 1000.0
            dm = np.maximum(d, 0); k = (dm ** 2).sum()
            # the base lifts about the pivot; the clamps on the lifting side share the moment; if no clamp lifts (k = 0) the base tips freely
            F = M * dm / k if k > 1e-9 else np.full(len(CL), np.inf)
            if worst is None or F.max() > worst["F_max_N"]:
                worst = dict(dir_deg=float(np.rad2deg(th)), F_max_N=float(F.max()), lever_mm=np.round(d * 1000, 0).tolist())
        out[f"{pn} | {name}"] = dict(worst, pad_r_mm=np.round(r, 0).tolist(), P_required_SF1p5_N=float(1.5 * worst["F_max_N"]), P_required_SF2_N=float(2 * worst["F_max_N"]))
W = 25.0     # N, base + pan servo + arm weight on the base footprint (assumed 2.5 kg)
for P in (200, 500, 1000, 2000, 3000):
    for mu in (0.3, 0.5, 0.7):
        out[f"sliding P={P} mu={mu}"] = dict(friction_N=float(mu * (2 * P + W)), sf_working=float(mu * (2 * P + W) / 150.0), sf_envelope=float(mu * (2 * P + W) / 300.0))
for P in (500, 1000, 2000, 3000):
    for nm, A in (("pad 15 mm dia", 177.0), ("pad 25 mm dia", 491.0), ("printed shoe 40 x 25", 1000.0)):
        out[f"crush P={P} {nm}"] = dict(pressure_MPa=float(P / A))
(REPO / "results/structural/c_clamp_check.json").write_text(json.dumps(out, indent=1))
for k, v in out.items():
    if k.startswith(("A", "B")): print(k, {a: b for a, b in v.items() if a in ("dir_deg", "F_max_N", "P_required_SF1p5_N", "lever_mm", "pad_r_mm")})
