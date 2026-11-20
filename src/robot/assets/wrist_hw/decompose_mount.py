import coacd, trimesh, numpy as np, sys
src, out = sys.argv[1], sys.argv[2]
m = trimesh.load(src)
cm = coacd.Mesh(m.vertices, m.faces)
parts = coacd.run_coacd(cm, threshold=float(sys.argv[3]) if len(sys.argv)>3 else 0.05, max_convex_hull=8, seed=0)
tot=0; pts=m.sample(20000)
import os; os.makedirs(out, exist_ok=True)
hulls=[]
for i,(v,f) in enumerate(parts):
    h=trimesh.Trimesh(v,f); hulls.append(h); tot+=h.volume
    h.export(f"{out}/c{i}.stl")
# coverage: fraction of surface samples within 0.3mm of union (inside any hull)
ins=np.zeros(len(pts),bool)
for h in hulls:
    ins |= h.contains(pts) | (np.abs(trimesh.proximity.signed_distance(h,pts))<0.3)
print(len(parts),"hulls; vol hulls %.0f vs mesh %.0f mm3; hull(full) vol %.0f; coverage %.4f"%(tot,m.volume,m.convex_hull.volume,ins.mean()))
