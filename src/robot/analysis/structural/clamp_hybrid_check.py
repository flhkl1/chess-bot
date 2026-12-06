"""Hand check of the hybrid hold-down (issue #61): steel toe clamps carry the base's uplift, the printed ring only locates the base laterally.
Four clamps at the rear corners and rear sides of the flange (contact patches inside the lip zone r >= 54 mm from the pan axis); rigid base tipping about its outline edge
(same model as base_frame_check.py, unilateral); clamp = steel (304 stainless) flat bar (w x t), tip contact at lever b_tip from the M5 bolt, heel (fulcrum) a_heel behind the bolt on a printed boss in COMPRESSION.
Bolt tension T = F (1 + b_tip / a_heel); clamp bending sigma = 6 F b_tip / (w t^2); bearing of the contact patch on the (printed) flange.  SF vs the steel yield and the M5 8.8 / T-nut capacity.
  python clamp_hybrid_check.py -> results/structural/clamp_hybrid_check.json"""
import json, pathlib, sys
import numpy as np
REPO = pathlib.Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "hardware/so101_extended_print/tools")); sys.argv = sys.argv[:1]
import build_base_frame as BF
base = __import__("trimesh").load(BF.BASE); O = BF.base_outline(base); outline = np.array(O.exterior.coords)
CL = [(-38.0, -9.0), (38.0, -9.0), (-50.0, 28.0), (50.0, 28.0)]          # clamp tip centres (x, z) on the flange flat top
PATCH = 10.0 * 2.6                                                        # contact area per clamp, mm2 (10 mm wide on the 2.6 mm flat top)
BT = [17.3, 17.3, 14.0, 14.0]                                           # bolt -> tip lever per clamp (rear: bolt (+-35,-26) to tip (+-38,-9); side: bolt (+-64,28) to tip (+-50,28))
A_HEEL, W, T = 22.0, 20.0, 4.0                                          # bolt -> heel (the far end of the 24 mm clamp lug) ; steel flat bar 20 x 4 mm                              # mm; steel flat bar 20 x 4 (304 yield 215 MPa); alternative 25 x 5
YIELD, BOLT_CAP, TNUT_CAP = 215.0, 8000.0, 1100.0      # 304 stainless flat bar (yield about 215 MPa), M5 8.8 bolt, T-nut flange in 12 mm ply (assumed)
out = {}
for name, M in (("working set 9.5 N.m", 9.5), ("envelope 29.2 N.m", 29.2)):
    worst = None
    for th in np.deg2rad(np.arange(0, 360, 5)):
        n = np.array([np.cos(th), np.sin(th)]); piv = (outline @ n).min(); d = np.array([(np.array(c) @ n - piv) for c in CL]) / 1000.0
        d = np.maximum(d, 0); k = (d ** 2).sum()
        F = M * d / k if k > 0 else np.zeros(4)                             # N per clamp (equal contact stiffness)
        if worst is None or F.max() > worst["F_max"]:
            worst = dict(dir_deg=float(np.rad2deg(th)), F_max=float(F.max()), F=np.round(F, 0).tolist())
    Fl = np.array(worst["F"]); Tb = max(Fi * (1 + b / A_HEEL) for Fi, b in zip(Fl, BT)); sig = max(6 * Fi * b / (W * T ** 2) for Fi, b in zip(Fl, BT)); F = worst["F_max"]
    worst.update(bolt_T_N=float(Tb), clamp_bend_MPa=float(sig), sf_clamp=float(YIELD / sig), sf_bolt=float(BOLT_CAP / Tb), sf_tnut=float(TNUT_CAP / Tb), contact_MPa=float(F / PATCH))
    out[name] = worst
(REPO / "results/structural/clamp_hybrid_check.json").write_text(json.dumps(out, indent=1))
for k, v in out.items(): print(k, {a: (round(b, 2) if not isinstance(b, list) else b) for a, b in v.items()})
