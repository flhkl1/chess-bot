"""Red-team: clamp preload vs sliding, desk-depth window for the sheet + clamps, pole, fastener bearing.  python rt_geom.py"""
import json
from pathlib import Path
import numpy as np
from rt_model import *

OUT = Path(__file__).resolve().parents[4] / "results" / "antitip_redteam"
Wd = load(); R = {}

# ---------------- 1. sliding / torsion of the K5 sheet vs clamp preload and friction
X, Y, t = 0.70, 0.80, 0.018
W_tot = (600 * t * X * Y + 1.5 + 0.71 + BASE_KG) * G
rh = np.mean([np.hypot(sx * (X / 2 - .02), sy * .25) for sx in (-1, 1) for sy in (-1, 1)])
need = {}
for k, (F, M) in Wd.items():
    Fh = np.hypot(F[:, 0], F[:, 1]).max()
    Mz = (np.abs(M[:, 2]) + np.hypot(F[:, 0], F[:, 1]) * 0.35).max()      # + friction torque of the force acting 0.35 m off the sheet centre (robot offset)
    need[k] = (Fh, Mz)
print("== sheet sliding: utilisation = SF*(Fh + Mz/rh) / (mu*(N + sumP) + mu_pad*sumP)   (their formula; > 1 = slides)  N = %.0f N, rh = %.2f m" % (W_tot, rh))
R["slide"] = {}
for mu in (0.15, 0.3):
    for P in (50, 100, 150, 200, 500):
        row = []
        for k, (F, M) in Wd.items():
            SF = SETS[k][1]; Fh, Mz = need[k]
            cap = mu * (W_tot + 4 * P) + mu * 4 * P
            u = SF * (Fh + Mz / rh) / cap; row.append(u); R["slide"][f"mu{mu}_P{P}_{k}"] = u
        print(f"   mu {mu}  P {P:3d} N/clamp  " + "  ".join(f"{k.split(' ')[0][:4]}.{k.split(' ',1)[1][:6]}={u:5.2f}" for k, u in zip(Wd, row)))

# ---------------- 2. desk depth window for clamping the sheet at both edges
print("== desk-depth window (sheet depth 700, board 456 = 8 x 57 mm, pan axis 52 mm from the rear edge, gap 113 mm)")
need_depth = 0.052 + 0.113 + 0.456
print("   minimum sheet/desk depth that holds the 57 mm board in reach: %.0f mm (pan axis at rear edge + 52, far board edge at %.0f mm)" % (need_depth * 1e3, need_depth * 1e3))
for sq in (45, 51, 57):
    print("   board of 8 x %d mm squares: far board edge %.0f mm from the rear sheet edge" % (sq, (0.052 + 0.113 + 8 * sq / 1e3) * 1e3))
print("   a C-clamp spine sits OUTSIDE the desk edge and its jaws reach in by the throat (typ. 50-65 mm for a 100 mm clamp): the sheet edge must lie within")
print("   [desk edge - throat, desk edge]: sheet 700 needs a desk 700..700+2*50 mm deep; a 600 mm student desk (sheet overhangs 100 mm) blocks the spine at both edges")
for D in (450, 500, 600, 650, 700, 750, 800):
    ov = 700 - D
    ok = (ov <= 0 and -ov <= 2 * 50)
    print(f"   desk depth {D} mm: sheet overhang {ov:+4d} mm -> both-edge clamps {'possible' if ok else 'NOT possible'}" + ("" if D >= need_depth * 1e3 else "; board does not fit in reach at all"))

# ---------------- 3. camera pole (doc: base 230 mm right, 165 mm behind the pan axis, 0.6 kg, CoM 0.45 m, lens 0.69 m)
print("== camera pole")
px, py = -0.165, 0.230
print("   pole base is %.0f mm behind the pan axis; the sheet's rear edge (and the desk edge the rear clamps grip) is 52 mm behind -> pole %.0f mm BEYOND the sheet/desk edge" % (165, 165 - 52))
print("   pole radius from the pan axis %.0f mm vs upper-arm length 282 mm (elbow circle at lift 0): bearing %.0f deg from forward vs pan limit 110 deg" % (np.hypot(px, py) * 1e3, np.degrees(np.arctan2(py, -px)) + 90 if False else np.degrees(np.arctan2(py, px))))
Wp, rb = 0.6 * G, 0.10
print("   free-standing pole with a 0.10 m base radius tips with a %.2f N sideways nudge at the 0.69 m lens (restoring %.2f N.m)" % (Wp * rb / 0.69, Wp * rb))
print("   10 N bump at the lens = 6.9 N.m; on a desk-edge clamp with jaws 40 mm apart that is %.0f N couple" % (6.9 / 0.04))

# ---------------- 4. fasteners
print("== fastener bearing / pull-through (hand calc)")
A_w = np.pi / 4 * (12 ** 2 - 5.5 ** 2)
for T in (150, 306, 600):
    print(f"   M4 x o12 washer on 12 mm ply at {T} N: {T/A_w:.1f} MPa vs ply compression perp. to grain ~4-8 MPa (creeps at sustained load)")
print("   pronged T-nut with the flange on the TOP face (the usual way round) resists pull-out by its 4 prongs only: ~150-350 N typical, not 600 N;")
print("   flange on the UNDERSIDE (bolt tension pulls the flange into the board) is the strong way round - the doc does not say which.")
json.dump(R, open(OUT / "rt_geom.json", "w"), indent=1, default=float)
