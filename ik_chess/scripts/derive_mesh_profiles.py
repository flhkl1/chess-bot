"""Derive radial (lathe) collision profiles from real Staunton OBJ meshes (chess-bot-pieces lib_staunton: Poly Haven CC0 and
Khronos 'ABeautifulGame') so they can be used as piece SETS (profiles drive grasp/collision; the real mesh is the visual and
shows knight yaw). Writes ik_chess/assets/mesh_profiles.json. Each type is scaled to Kripner's height for that type (the OBJs are individually normalised); the mesh keeps its own radial shape."""
import json, sys
from pathlib import Path
import numpy as np, trimesh
MESH_DIR = Path(sys.argv[1] if len(sys.argv) > 1 else "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/meshes/lib_staunton")
KR_MASS = dict(K=0.0128, Q=0.0070, R=0.0053, B=0.0039, N=0.0076, P=0.0022)
out = {}
for prefix in ("polyhaven_staunton", "khronos_abeautifulgame"):
    meshes = {}
    for t in "KQRBNP":
        m = trimesh.load(MESH_DIR / f"{prefix}_{t}0.obj", force="mesh")
        v = np.asarray(m.vertices, float)
        up = int(np.argmax(v.max(0) - v.min(0)))
        meshes[t] = (v, up)
    ph = {t: (meshes[t][0][:, meshes[t][1]].max() - meshes[t][0][:, meshes[t][1]].min()) for t in "KQRBNP"}
    KH = dict(K=.063, Q=.0573, R=.0383, B=.0542, N=.0474, P=.0339)      # each OBJ is normalised alone: use Kripner's type heights
    ent = {}
    for t in "KQRBNP":
        v, up = meshes[t]
        s = KH[t] * (1.04 if prefix.startswith("khronos") else 1.0) / ph[t]
        ent.setdefault("scales", {})[t] = s
        v = v * s
        lat = [i for i in range(3) if i != up]
        z = v[:, up] - v[:, up].min()
        base = v[z < 0.002][:, lat]
        c = base.mean(0)
        rr = np.linalg.norm(v[:, lat] - c, axis=1)
        h = float(z.max())
        n = int(np.ceil(h / 0.005))
        rs = []
        for k in range(n):
            sel = (z >= k * 0.005) & (z < (k + 1) * 0.005)
            rs.append(float(rr[sel].max() * 1000) if sel.any() else (rs[-1] if rs else 5.0))
        ent[t] = dict(h=h, mass=KR_MASS[t] * (h / {"K": .063, "Q": .0573, "R": .0383, "B": .0542, "N": .0474, "P": .0339}[t]) ** 3,
                      r=rs, up=up, center=c.tolist())
        print(prefix, t, "h=%.1f mm base r=%.1f" % (h * 1000, rs[0]))
    out[prefix] = ent
json.dump(out, open(Path(__file__).resolve().parents[1] / "ik_chess" / "assets" / "mesh_profiles.json", "w"))
