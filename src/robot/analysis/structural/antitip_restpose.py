"""Explicit compact rest pose (rest-pose agent a5177cd, PR 70): follower q = [-110, +14, +87, -83] deg (pan, lift, elbow, wrist), TCP z 23 mm, highest point 387 mm.
Loads: gravity + spring at rest, plus a 30 N human push (any horizontal direction, and up/down) at the TCP and at the highest point of the arm (rigid arm, conservative).
python antitip_restpose.py"""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import stability_whole as sw, stability_fix as sf, antitip_rt as rt, antitip_designs as dsg
from antitip_data import EXT

fol, led, robot, Z = rt.sets(); a = sw.Arm(0.06, ext=EXT)
q = np.radians([-110.0, 14.0, 87.0, -83.0])
F0, M0, tau, tcp = a.eval(q); d, m = a.d, a.m
pts = {"TCP": tcp, "elbow": d.xanchor[m.body_jntadr[m.body("lower_arm").id]].copy(), "wrist": d.xanchor[m.body_jntadr[m.body("wrist").id]].copy()}
top = max((d.xpos[m.body(b).id] for b in ("upper_arm", "lower_arm", "wrist", "gripper")), key=lambda p: p[2]); pts["highest body origin"] = top.copy()
print("servo torque at rest (N.m):", np.round(tau, 2), " heights mm:", {k: round(float(v[2] * 1e3)) for k, v in pts.items()}, " static wrench F", np.round(F0, 2), "M", np.round(M0, 2))
U = np.array([[np.cos(t), np.sin(t), 0.0] for t in np.radians(np.arange(0, 360, 10))] + [[0, 0, 1.0], [0, 0, -1.0]])
Fs, Ms, info = [F0], [M0], [np.zeros(8)]
for k, p in pts.items():
    for u in U:
        f = 30.0 * u; Fs.append(F0 + f); Ms.append(M0 + np.cross(p - a.O, f)); info.append(np.zeros(8))
W = dict(F=np.array(Fs), M=np.array(Ms), info=np.array(info))
print("max |M_xy| about the pan axis incl. the 30 N pushes:", round(float(np.hypot(W["M"][:, 0], W["M"][:, 1]).max()), 1), "N.m (work-set stall 9.1, envelope 29.2)")
R = {}
for nm, sh in [("plate 250 + 4 corner bolts 1000 N", dsg.plate(robot, sf.corner_holds(0.25, 0.25, 0.02, 1000.0, 1000.0)))]:
    r = sf.assess(sh, [(0, W)], 1.5); R[nm] = r["holds"]["req_pull_per_fastener_N"]; print(nm, "required pull per fastener at SF 1.5:", round(R[nm]), "N")
for mu in (0.5, 0.8):
    for b in (0.0, 6.5, 13.0):
        sh = rt.sheet_v2(robot, 0.72, False, lambda X, Y: [], mu, mass_per_m2=rt.MDF)
        sh.masses += [(sx * 0.33, sy * 0.35, 0.05, b / 4) for sx in (-1, 1) for sy in (-1, 1)]; sh.Wtot = sum(x[3] for x in sh.masses) * sf.G
        r = sf.assess(sh, [(0, W)], 1.5)["free"]; R[f"platform feet mu {mu} ballast {b}"] = (r["tip_SF"], r["slide_SF"]); print(f"platform on feet mu {mu}, ballast {b:4.1f} kg: tip SF {r['tip_SF']:.2f} slide SF {r['slide_SF']:.2f} (target 1.5)")
for mu in (0.15, 0.3, 0.5):
    row = []
    for md in (15.0, 30.0):
        row.append(rt.min_ballast(robot, [("rest pose + 30 N pushes", 1.5, [(0, W)])], 0.72, rt.MDF * 0.72 * 0.8, mu, md, False))
    R[f"desk floor mu {mu}"] = row; print(f"desk as ground, floor mu {mu}: ballast for desk 15 / 30 kg:", [None if x is None else round(x, 1) for x in row])
json.dump(R, open(rt.OUT / "antitip_restpose.json", "w"), indent=1, default=float)
