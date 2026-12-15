"""6.7 hand check at shoulder_lift -55 deg: gap between the bracket anchor's OUTER stack (washer + bolt head) and the upper-arm plates; and the arm anchor's stack vs the bracket.
 python clearance.py <outdir> -> clearance.json (+ nearest points for the page)"""
import json, sys, pathlib, numpy as np, trimesh
from scipy.spatial import cKDTree
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw
S = J.scene(); out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); POSE = "clear55"
def tm(ob): return trimesh.Trimesh(np.array(ob["v"]), np.array([f for f in ob["f"]]), process=False)
def quads(m): return m
def stack_meshes(which):
    objs = hw.pin_stack(S, POSE, which, 0.0, with_spring_hook=False); bolt, w1, w2, nut = objs[:4]
    return dict(bolt=tm(bolt), w1=tm(w1), w2=tm(w2), nut=tm(nut))
def tri(m):  # quads -> triangles
    return m
def mk(ob):
    f = []
    for q in ob["f"]:
        f.append(q[:3]); 
        if len(q) == 4: f.append([q[0], q[2], q[3]])
    return trimesh.Trimesh(np.array(ob["v"]), np.array(f), process=False)
def stack(which):
    objs = hw.pin_stack(S, POSE, which, 0.0, with_spring_hook=False); return [mk(o) for o in objs[:4]]
def part_mesh(pid):
    p = next(q for q in S["parts"] if q["id"] == pid); m = trimesh.load(p["stl"], force="mesh"); M = np.array(S["poses"][POSE][pid])
    v = m.vertices*p["scale"]; return trimesh.Trimesh(v@M[:3, :3].T+M[:3, 3], m.faces, process=False)
def mind(a_meshes, b_mesh, n=400000):
    A = np.vstack([m.sample(20000) for m in a_meshes]); B = b_mesh.sample(n); d, i = cKDTree(B).query(A); k = np.argmin(d); return float(d[k])*1000, A[k], B[i[k]]
res = {}
bs = stack("bracket"); outer_b = [bs[0], bs[1]]            # bolt (head + shank) and outer washer
# the bolt shank continues through the boss, so only count the outer stack: head + washer (shank excluded by cutting at the washer plane)
head_w = [bs[1]]; bolt_head = bs[0]
v = bolt_head.vertices; o, yd = hw.anchor_frame(S, POSE, "bracket"); s = (v-o)@yd*1000; keep = s < -21.0   # head side of the washer: y < -21 mm relative to the hook plane +(-18.3) -> kit y
# kit y of a vertex = Y_HOOK + s ; head spans kit y -24.55..-21.8 ; shank is y > -21.8
yk = hw.Y_HOOK+s; head_pts = trimesh.Trimesh(v, bolt_head.faces, process=False)
sel = [mk_ for mk_ in []]
up = part_mesh("upper_arm"); br = part_mesh("bracket")
def sample_stack(meshes, n=15000): return [m.sample(n) for m in meshes]
# bracket anchor outer stack = washer 1 + head ; to avoid the shank, sample the bolt and keep points with kit y < -21.8
def outer_pts(which):
    o, yd = hw.anchor_frame(S, POSE, which); b, w1, w2, nut = stack(which); P = []
    for m in (b, w1):
        pts = m.sample(30000); y = hw.Y_HOOK+((pts-o)@yd)*1000; P.append(pts[y < -20.5])
    return np.vstack(P)
def inner_pts(which):
    o, yd = hw.anchor_frame(S, POSE, which); b, w1, w2, nut = stack(which); P = []
    for m in (w2, nut): P.append(m.sample(15000))
    pts = b.sample(30000); y = hw.Y_HOOK+((pts-o)@yd)*1000; P.append(pts[y > hw.ANCH[which]["y_boss_in"]])
    return np.vstack(P)
def gap(A, mesh, n=500000):
    B = mesh.sample(n); d, i = cKDTree(B).query(A); k = np.argmin(d); return float(d[k])*1000, A[k], B[i[k]]
g1 = gap(outer_pts("bracket"), up); res["bracket_outer_stack_to_upper_arm_mm"] = g1[0]
g2 = gap(outer_pts("upper_arm"), br); res["arm_outer_stack_to_bracket_mm"] = g2[0]
g3 = gap(inner_pts("bracket"), up); res["bracket_inner_stack_to_upper_arm_mm"] = g3[0]
g4 = gap(inner_pts("upper_arm"), br); res["arm_inner_stack_to_bracket_mm"] = g4[0]
res["pts"] = dict(b_outer=[g1[1].tolist(), g1[2].tolist()], a_outer=[g2[1].tolist(), g2[2].tolist()])
json.dump(res, open(out/"clearance.json", "w"), indent=1); print(json.dumps({k: v for k, v in res.items() if k != "pts"}, indent=1))
