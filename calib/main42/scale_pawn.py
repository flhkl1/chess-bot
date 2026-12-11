"""calib/piece_profiles.json: the pawn scaled to the 42 mm board's wooden pawn (34.4 mm tall, measured by the overhead reader and triangulation;
the profile's pawn is Jack's 28 mm one): r(z') = s * r(z'/s), resampled on 5 mm slices, s = 34.4/28 (main 2026-12-06)."""
import json, shutil, numpy as np
p = "calib/piece_profiles.json"; shutil.copy(p, "calib/main42/piece_profiles.jack.json")
d = json.load(open(p)); paw = d["measured"]["pawn"]
h0 = paw["h"] * 1000.0; r0 = np.array(paw["r"], float); s = 34.4 / h0
z0 = np.array([min(2.5 + 5 * i, (5 * i + h0) / 2.0 if 5 * i + 5 > h0 else 2.5 + 5 * i) for i in range(len(r0))])
h1 = 34.4; n1 = int(np.ceil(h1 / 5.0))
z1 = np.array([2.5 + 5 * i if 5 * i + 5 <= h1 else (5 * i + h1) / 2.0 for i in range(n1)])
r1 = s * np.interp(z1 / s, z0, r0)
paw.update(h=round(h1 / 1000.0, 4), r=[round(float(v), 2) for v in r1], mass=round(paw["mass"] * s ** 3, 4), h_spread_mm=[h1, h1],
           note="scaled x%.3f from Jack's 28 mm pawn to the 42 mm board's 34.4 mm wooden pawn (main 2026-12-06); Jack's in calib/main42/piece_profiles.jack.json" % s)
json.dump(d, open(p, "w"), indent=1)
print("pawn: h 28 -> 34.4 mm, r", [round(float(v), 1) for v in r0], "->", paw["r"], "mass", paw["mass"])
