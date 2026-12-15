"""Cover render, module 9.1 joint-range panels, module 8 (base hold-down: shoes, foam + mat, clamps).  python s3b_job.py <outdir>"""
import json, sys, pathlib, math, numpy as np, trimesh
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw, reg, scene_build as sb
S = J.scene(); out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); HW = reg.HW; Z = np.array([0, 0, 1.0])
def azel(v): v = v/np.linalg.norm(v); return math.degrees(math.atan2(v[1], v[0])), math.degrees(math.asin(v[2]))
frames = []; meta = {}
# ---- cover: whole arm leaning back, pins + spring
POSE = "hookup"; ob, yb = hw.anchor_frame(S, POSE, "bracket"); oa, ya = hw.anchor_frame(S, POSE, "upper_arm")
sp = hw.spring(ob, oa, bulge_dir=np.cross(yb, (oa-ob)/np.linalg.norm(oa-ob)), bulge_mm=10)
pts = np.array([np.array(S["poses"][POSE][p["id"]])[:3, 3] for p in S["parts"]]); c = (pts.max(0)+pts.min(0))/2
frames.append(dict(out=str(out/"cover.png"), res=[1400, 1400], cam=J.cam(c, -50, 20, 0.80), objs=J.objs(S, POSE)+hw.pin_stack(S, POSE, "bracket", 0.0, False)+hw.pin_stack(S, POSE, "upper_arm", 0.0, False)+[sp]))
# ---- 9.1 panels
for k in ("r_lift_back", "r_lift_fwd", "r_elbow_fold", "r_elbow_open", "r_wrist_up", "r_wrist_down"):
    pts = np.array([np.array(S["poses"][k][p["id"]])[:3, 3] for p in S["parts"]]); c = (pts.max(0)+pts.min(0))/2
    frames.append(dict(out=str(out/f"p9_{k}.png"), res=[700, 700], cam=J.cam(c, -90, 6, 0.95), objs=J.objs(S, k)))
# ---- module 8
Tus, e, med = reg.register_print_to_sim(HW/"upstream/SO-ARM100/STL/SO101/Individual/Base_SO101.stl", sb.FULL/"base_so101_v2.stl"); meta["base_icp_mm"] = e
Mb = np.array(S["poses"]["zero"]["base"]); Rw = Mb[:3, :3]@Tus[:3, :3]
def cad2w(p):
    p = np.asarray(p, float); ps = Tus[:3, :3]@p+Tus[:3, 3]; return Mb[:3, :3]@(ps/1000.0)+Mb[:3, 3]
def cadmesh(V, F, col, off=(0, 0, 0)):
    V = np.array([cad2w(np.asarray(v)+np.asarray(off)) for v in V]); return hw.prim(V, F, col)
def cbox(x0, x1, y0, y1, z0, z1, col, off=(0, 0, 0)):
    V = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    F = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]; return cadmesh(V, F, col, off)
shoe = trimesh.load(HW/"stl/cclamp_shoe/Cclamp_shoe.stl", force="mesh")
def shoe_obj(side, off=(0, 0, 0)):
    v = shoe.vertices; u, h, zl = v[:, 0], v[:, 1], v[:, 2]
    P = np.stack([47.5+u, h, 24-12.5+zl], 1) if side > 0 else np.stack([-(47.5+u), h, 24+12.5-zl], 1)
    return cadmesh(P, shoe.faces, J.COL["new"], off)
def tri_to_mesh(m): return m
WOOD = (0.86, 0.74, 0.55); CORK = (0.70, 0.52, 0.34); FOAM = (0.12, 0.12, 0.13); CL = (0.28, 0.45, 0.8)
def clamp(side, off=(0, 0, 0)):
    xs = side*59.5; o = []
    o.append(cbox(xs-8, xs+8, 26, 34, -42, 36, CL, off)); o.append(cbox(xs-8, xs+8, -61, 34, -42, -32, CL, off)); o.append(cbox(xs-8, xs+8, -61, -53, -42, 36, CL, off))
    o.append(cbox(xs-4, xs+4, 34, 62, 20, 28, hw.STEEL, off)); o.append(cbox(xs-22, xs+22, 60, 66, 22, 26, hw.STEEL, off)); o.append(cbox(xs-10, xs+10, 25.8, 28, 14, 34, (0.2, 0.2, 0.22), off)); return o
base_vis = ["base", "base_motor_holder", "waveshare_plate", "motor1", "bracket", "motor_holder_base", "motor2"]
xc, yc, zc = Rw@np.array([1.0, 0, 0]), Rw@np.array([0, 1.0, 0]), Rw@np.array([0, 0, 1.0])
dv = -zc*0.9+yc*0.55+xc*0.45; az, el = azel(dv); cen = cad2w((0, 20, 20))
meta["cad_axes_world"] = dict(x=xc.tolist(), y=yc.tolist(), z=zc.tolist())
up = lambda mm_: tuple(np.array([0, mm_, 0.0]))
objs = J.objs(S, "zero", only=set(base_vis)); objs += [shoe_obj(1, up(55)), shoe_obj(-1, up(55))]
objs.append(hw.line(cad2w((59.5, 25.8, 24)), cad2w((59.5, 25.8+55, 24)), 0.0007, (0.1, 0.4, 0.95)))
objs.append(hw.arrow(cad2w((0, 30, -22)), cad2w((0, 30, -62)), r=0.003, col=(0.1, 0.4, 0.95)))
cam8 = J.cam(cen, az, el, 0.30); frames.append(dict(out=str(out/"m8_1.png"), res=[1400, 1400], cam=cam8, objs=objs))
# 8.2 one foam strip on each ear top, shoes on top of them, cork mat under the base
objs = J.objs(S, "zero", only=set(base_vis))
objs += [cbox(-95, 95, -3, 0, -22, 85, CORK), cbox(47.5, 54.5, 17.5, 18.5, 11.5, 36.5, FOAM, up(16)), cbox(-54.5, -47.5, 17.5, 18.5, 11.5, 36.5, FOAM, up(16)), shoe_obj(1, up(40)), shoe_obj(-1, up(40))]
objs.append(hw.arrow(cad2w((0, 30, -22)), cad2w((0, 30, -62)), r=0.003, col=(0.1, 0.4, 0.95)))
frames.append(dict(out=str(out/"m8_2.png"), res=[1400, 1400], cam=cam8, objs=objs))
# 8.3 shoes + clamps + table
objs = J.objs(S, "zero", only=set(base_vis)); objs += [cbox(-95, 95, -3, 0, -22, 85, CORK), cbox(-160, 160, -28, -3, -24, 150, WOOD), shoe_obj(1), shoe_obj(-1), cbox(47.5, 54.5, 17.5, 17.8, 11.5, 36.5, FOAM), cbox(-54.5, -47.5, 17.5, 17.8, 11.5, 36.5, FOAM)]+clamp(1)+clamp(-1)
frames.append(dict(out=str(out/"m8_3.png"), res=[1400, 1400], cam=J.cam(cen, az, el, 0.36), objs=objs))
meta["m8_cam"] = [cam8, J.cam(cen, az, el, 0.36)]; meta["labels"] = dict(shoe_tip=cad2w((59.5, 25.8+55, 24)).tolist(), ear_top=cad2w((59.5, 17.8, 24)).tolist(), pad=cad2w((59.5, 28, 24)).tolist(), rear_tip=cad2w((0, 30, -66)).tolist(), foam=cad2w((51, 19, 24)).tolist(), table_edge=cad2w((0, -15, -24)).tolist(), pan_axis=cad2w((0, 20, 45.2)).tolist())
json.dump(dict(res=[1400, 1400], transparent=True, frames=frames), open(out/"s3b_job.json", "w")); json.dump(meta, open(out/"s3b_meta.json", "w"), indent=1); print(meta["base_icp_mm"], len(frames))
