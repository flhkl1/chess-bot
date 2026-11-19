"""Hand/numerical check of the printed base capture frame (issues #61, #32) under the base-joint loads of docs/ANTI_TIP.md.

Load path: arm -> pan servo -> base flange -> (lips pressing the flange down, bearing on the plate) and frame walls (horizontal) -> four M5 lugs -> plate.
Base joint loads (docs/ANTI_TIP.md, rest-pose and tier tables): overturning moment about a horizontal axis through the pan axis, working set 9.5 N.m
(30 N pushes anywhere, compact rest pose), envelope 29.2 N.m (upright arm, servo stall); horizontal force 150 N (collision stall) working, 300 N envelope (assumed 2x).
Model (rigid base, rigid plate): the base tips about the extreme point of its outline opposite to the moment direction; every lip point at distance d from that
pivot (along the moment direction) takes tension proportional to d: F_i = M d_i / sum(d_j^2) per unit lip area (tension-only, 0.3 mm gap ignored); the worst direction
is found by scanning 360 degrees.  Lip = cantilever (width w, thickness t) from the wall: sigma = 6 q w^2 / (2 t^2) for the line load q (N/mm); lugs: head bearing / punching
shear on the 5 mm floor; wall: horizontal bearing.  ASA allowables: in-plane strength 52 MPa (Bambu TDS), interlayer 35 x 0.5 = 17.5 MPa, shear 0.6 x those.
  python base_frame_check.py   (needs shapely/trimesh: ~/.cache/claude-scratch/hw/geo/bin/python)"""
import json, pathlib, sys
import numpy as np
REPO = pathlib.Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "hardware/so101_extended_print/tools")); sys.argv = sys.argv[:1]
import build_base_frame as B
base, O, pocket, ring, lip, body = B.build()
pts = []
for g in (lip.geoms if hasattr(lip, "geoms") else [lip]):
    from shapely.geometry import MultiPoint
    minx, miny, maxx, maxy = g.bounds
    xs = np.arange(minx, maxx, 1.0); zs = np.arange(miny, maxy, 1.0)
    from shapely import contains_xy
    X, Z = np.meshgrid(xs, zs); m = contains_xy(g, X.ravel(), Z.ravel()); pts += list(zip(X.ravel()[m], Z.ravel()[m]))
P = np.array(pts); dA = 1.0                                    # 1 mm2 per sample
# contact: the lip bears on the flange only where it overlaps the flat top of the base flange (the flat top is narrower than the 7 mm lip: red team 2, PR #66)
from shapely import contains_xy as _cxy
flat_top = O.buffer(-2.6); P_all = P; P = P[_cxy(flat_top, P[:, 0], P[:, 1])]
print('lip plan samples', len(P_all), 'in contact with the flat top', len(P), 'mm2')
outline = np.array(O.exterior.coords)
T_LIP, W_LIP = B.LIP_T, B.LIP_W
SIG_IP, SIG_Z = 52.0, 17.5
res = {}
for name, M in (("working set 9.5 N.m", 9.5), ("envelope 29.2 N.m", 29.2)):
    worst = None
    for th in np.deg2rad(np.arange(0, 360, 5)):
        n = np.array([np.cos(th), np.sin(th)]); piv = (outline @ n).min()
        d = (P @ n - piv) / 1000.0                              # m
        k = (d ** 2 * dA * 1e-6).sum()                          # sum d^2 dA in m2.m2 -> stress-like
        sigma_c = M * d / k * 1e-6                              # N/mm2 contact pressure on the lip underside (tension through the lip) per unit area
        # lip pressure p (N/mm2) on a lip of width w: line load q = p * w (N/mm of lip length); bending of the 3 mm cantilever
        p = sigma_c.max(); q = p * W_LIP; sb = 3 * q * W_LIP ** 2 / T_LIP ** 2 / W_LIP * 1.0   # sigma = 6 M'/t^2, M' = p w^2 / 2 -> 3 p w^2 / t^2
        sb = 3 * p * W_LIP ** 2 / T_LIP ** 2
        F = (sigma_c * dA).sum()
        if worst is None or sb > worst["sigma_bend_MPa"]:
            worst = dict(dir_deg=float(np.rad2deg(th)), pressure_max_MPa=float(p), sigma_bend_MPa=float(sb), lip_force_total_N=float(F), sf_inplane=float(SIG_IP / sb), sf_interlayer_pressure=float(SIG_Z / p))
    res[name] = worst
# lugs: 4 bolts at the corners of an 80 x 102 mm rectangle: pull per bolt from the moment (one pair lifting), head on a 5 mm floor around O10.5
for name, M, Fh in (("working set", 9.5, 150.0), ("envelope", 29.2, 300.0)):
    pull = M / 0.080 / 2 * 1.0 if M else 0; pull = max(M / 0.080, M / 0.102) / 2 * 1.5     # worst direction, x1.5 for the non-uniform share of two bolts
    punch = np.pi * (B.CBORE_D + B.HOLE_D) / 2 * B.FLOOR; tau_allow = 0.6 * SIG_IP
    res[f"lugs {name}"] = dict(pull_per_bolt_N=float(pull), shear_per_bolt_N=float(Fh / 4), floor_punch_SF=float(punch * tau_allow / pull), bolt_M5_pull_SF=float(8000 / pull),
                              wall_bearing_MPa=float(Fh / (6.0 * 5.0 * 14.0)))
out = REPO / "results/structural/base_frame_check.json"; out.write_text(json.dumps(res, indent=1))
for k, v in res.items(): print(k, {a: round(b, 2) for a, b in v.items()})
