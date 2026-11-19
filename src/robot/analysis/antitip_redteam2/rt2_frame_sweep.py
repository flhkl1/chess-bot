"""Claim A(2): does the capture frame foul the rotating bracket, the arm links or the spring over the whole joint grid?
Own voxel model of the frame (0.5 mm, built from the same 2-D polygons as build_base_frame.py, but rasterised independently) + Euclidean distance transform;
arm surface points (MuJoCo model of the long arm, all moving mesh geoms) and the spring line (post -> ear) per pose, plus the printed spring-post bracket (stl/springs/world) over pan.
Writes results/antitip_redteam2/frame_sweep.json.  Run through dibs (moderate RAM)."""
import sys, os, json, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rt2_common import *
AT = os.path.expanduser("~/.cache/claude-scratch/hw-rt2/at/src/robot/analysis/structural")
sys.path.insert(0, AT)
import mujoco, trimesh
from scipy import ndimage
from shapely import contains_xy
from shapely.geometry import Point
from shapely.ops import unary_union
import stability_whole as sw
from loads import spring_force
from antitip_data import EXT

t0 = time.time()
geo = base_geometry(); b = geo["builder"]
ring, lip, pocket = geo["ring"], geo["lip"], geo["pocket"]
# the frame built independently: tall = ring near lips; bosses; holes
zone_lip = lip
tall = ring.intersection(lip.buffer(3.0)).buffer(0)
boss = []
for (bx, bz) in b.BOLTS:
    c = Point(bx, bz).buffer(b.BOSS_R, 48); near = ring.buffer(0.5).intersection(Point(bx, bz).buffer(b.BOSS_R + 14))
    boss.append(unary_union([c, near]).convex_hull.difference(pocket))
boss = unary_union(boss)
H = 0.5
xs = np.arange(-50.0, 100.0, H)       # body frame x_b (mm) = z_s - 6.3647
ys = np.arange(-75.0, 75.0, H)        # body frame y_b = x_s
zs = np.arange(-2.4, 22.0, H)         # body frame z_b = y_s - 2.4
OFF = 6.3647
XS, YS = np.meshgrid(xs + OFF, ys, indexing="ij")     # (z_s, x_s)... shapely polygons are in (x_s, z_s): contains_xy(poly, x_s, z_s)
def mask(poly): return contains_xy(poly, YS.ravel(), XS.ravel()).reshape(XS.shape)
m_ring, m_tall, m_lip, m_boss = mask(ring), mask(tall), mask(lip), mask(boss)
holes = np.zeros_like(m_ring); cb = np.zeros_like(m_ring)
for (bx, bz) in b.BOLTS:
    d = np.hypot(YS - bx, XS - bz); holes |= d < b.HOLE_D / 2; cb |= d < b.CBORE_D / 2
occ = np.zeros((len(xs), len(ys), len(zs)), bool)
for k, z in enumerate(zs):
    h = z + 2.4                                        # height above the table (y_s)
    o = np.zeros_like(m_ring)
    if 0 <= h < b.H_WALL: o |= m_ring | m_boss
    if 0 <= h < b.FLANGE_TOP + b.LIP_GAP + b.LIP_T: o |= m_tall
    if b.FLANGE_TOP + b.LIP_GAP <= h < b.FLANGE_TOP + b.LIP_GAP + b.LIP_T: o |= m_lip
    if 0 <= h < b.BOSS_H: o &= ~holes
    if b.FLOOR <= h < b.BOSS_H: o &= ~cb
    occ[:, :, k] = o
print("voxels occupied", occ.sum(), "volume cm3", occ.sum() * H ** 3 / 1000, "(build_base_frame body volume cm3 = %.1f)" % (geo["body"].volume / 1000), f"{time.time()-t0:.0f}s", flush=True)
dist = ndimage.distance_transform_edt(~occ, sampling=H)       # mm to the nearest frame voxel (0 inside)


def clearance(P):
    """min distance (mm) from points P (n,3) body frame (mm) to the frame; points outside the grid get 99."""
    i = np.rint((P[:, 0] - xs[0]) / H).astype(int); j = np.rint((P[:, 1] - ys[0]) / H).astype(int); k = np.rint((P[:, 2] - zs[0]) / H).astype(int)
    ok = (i >= 0) & (i < len(xs)) & (j >= 0) & (j < len(ys)) & (k >= 0) & (k < len(zs))
    d = np.full(len(P), 99.0); d[ok] = dist[i[ok], j[ok], k[ok]]
    return d

arm = sw.Arm(0.06, ext=EXT); m, d = arm.m, arm.d
pan_O = arm.O[:2] * 1000
# surface point clouds of the moving mesh geoms in the geom frame
rng = np.random.default_rng(0)
clouds = {}
static = {}
for g in range(m.ngeom):
    if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH: continue
    if int(m.geom_bodyid[g]) == 0: continue
    if m.geom_group[g] == 3 and m.geom_bodyid[g] != arm.base: continue      # collision duplicates (convex pieces): the visual meshes carry the real shape
    ms = m.geom_dataid[g]; v0, nv = m.mesh_vertadr[ms], m.mesh_vertnum[ms]; f0, nf = m.mesh_faceadr[ms], m.mesh_facenum[ms]
    V = m.mesh_vert[v0:v0 + nv]; Fc = m.mesh_face[f0:f0 + nf]
    tm = trimesh.Trimesh(V, Fc, process=False); P = trimesh.sample.sample_surface(tm, 3000, seed=0)[0]
    (static if m.geom_bodyid[g] == arm.base else clouds)[g] = P
print("moving geoms", len(clouds), [m.body(int(m.geom_bodyid[g])).name for g in clouds][:30], flush=True)

mujoco.mj_kinematics(m, d)
print("static base-body parts vs the frame (mm; 0.3 = the pocket clearance; <0.3 touching; 0 = overlapping):", flush=True)
static_res = {}
for g, P in static.items():
    W = (d.geom_xpos[g] + P @ d.geom_xmat[g].reshape(3, 3).T) * 1000.0; c = clearance(W)
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]); xy = W[np.argmin(c)]
    static_res[nm] = dict(min_mm=float(c.min()), n_points_inside_frame=int((c <= 0.01).sum()), n_points_within_0p3=int((c < 0.29).sum()), at_body_xyz_mm=[round(float(v), 1) for v in xy],
                          bounds_mm=[[round(float(v), 1) for v in W.min(0)], [round(float(v), 1) for v in W.max(0)]])
    print("  ", nm, static_res[nm], flush=True)
Qs = sw.filter_poses(arm, sw.pose_grid((9, 9, 9, 7)))
Q = np.array([q for q in Qs if arm.eval(q)])        # valid poses
print("poses", len(Q), flush=True)
from scipy.spatial import cKDTree
mujoco.mj_kinematics(m, d)
Bpts = np.vstack([(d.geom_xpos[g] + P @ d.geom_xmat[g].reshape(3, 3).T) * 1000.0 for g, P in static.items()])
btree = cKDTree(Bpts)
coll = []
worst = {}
res_pose = []
mn = {"all moving geoms": (1e9, None), "spring centreline": (1e9, None)}
by_body = {}
for qi, q in enumerate(Q):
    arm.eval(q)                                         # sets qpos + kinematics
    mujoco.mj_kinematics(m, d)
    for g, P in clouds.items():
        W = (d.geom_xpos[g] + P @ d.geom_xmat[g].reshape(3, 3).T) * 1000.0
        c = clearance(W); cm = c.min()
        bn = m.body(int(m.geom_bodyid[g])).name
        if cm < by_body.get(bn, (1e9,))[0]: by_body[bn] = (float(cm), [round(float(x), 3) for x in q])
        if cm < mn["all moving geoms"][0]: mn["all moving geoms"] = (float(cm), [round(float(x), 3) for x in q])
    cf_all = 1e9; cb_all = 1e9
    for g, P in clouds.items():
        W = (d.geom_xpos[g] + P @ d.geom_xmat[g].reshape(3, 3).T) * 1000.0
        cf_all = min(cf_all, float(clearance(W).min())); cb_all = min(cb_all, float(btree.query(W)[0].min()))
    if cf_all < 2.0:
        tcp = d.site_xpos[arm.sid] * 1000
        coll.append(dict(q_deg=[round(float(np.degrees(x))) for x in q], frame_mm=round(cf_all, 2), stock_base_mm=round(cb_all, 2), tcp_radius_mm=round(float(np.hypot(*(tcp[:2] - pan_O))), 0), tcp_z_mm=round(float(tcp[2]), 0)))
    F, pa, pb, L, T = spring_force(m, d, arm.spring_spec)
    t = np.linspace(0, 1, 60)[:, None]; S = (pa[None] * (1 - t) + pb[None] * t) * 1000.0
    cs = clearance(S).min()
    if cs < mn["spring centreline"][0]: mn["spring centreline"] = (float(cs), [round(float(x), 3) for x in q])
print("min clearance (mm), mujoco arm (stock meshes) vs frame:", mn, f"{time.time()-t0:.0f}s", flush=True)
print("by body", by_body, flush=True)

# printed spring-post bracket (world frame of the print kit) rotating about the pan axis: clearance vs pan angle
br = trimesh.load(KIT / "stl/springs/world/Rotation_Pitch_SO101_springpost_world.stl", force="mesh")
Pb = trimesh.sample.sample_surface(br, 60000, seed=1)[0]       # body frame mm at pan 0
cl_pan = []
for ang in np.radians(np.arange(0, 360, 2.0)):
    c, s = np.cos(ang), np.sin(ang); R = np.array([[c, -s], [s, c]])
    Pr = Pb.copy(); Pr[:, :2] = (Pb[:, :2] - pan_O) @ R.T + pan_O
    cl_pan.append(float(clearance(Pr).min()))
print("printed bracket + spring post vs frame, min over pan (deg step 2): clearance", round(min(cl_pan), 2), "mm at pan", int(np.argmin(cl_pan) * 2), "deg; max", round(max(cl_pan), 2), flush=True)
# same, tilted by the pan-bearing play / base compliance: rotate the bracket about a horizontal axis through the pan point by tilt (deg)
tilt = {}
for tdeg in (0.5, 1.0, 2.0):
    best = 1e9
    for ang in np.radians(np.arange(0, 360, 6.0)):
        for ta in np.radians(np.arange(0, 360, 45.0)):
            ax = np.array([np.cos(ta), np.sin(ta), 0.0]); K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]]); th = np.radians(tdeg)
            Rt = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
            c, s = np.cos(ang), np.sin(ang); Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
            o3 = np.array([pan_O[0], pan_O[1], 0.0])
            Pr = ((Pb - o3) @ Rz.T) @ Rt.T + o3
            best = min(best, float(clearance(Pr).min()))
    tilt[str(tdeg)] = round(best, 2)
print("tilted bracket clearance (deg: mm):", tilt)
print("poses with arm-frame clearance < 2 mm:", len(coll), "of", len(Q), "; of which the same pose also within 2 mm of the STOCK base:", sum(1 for c in coll if c["stock_base_mm"] < 2.0), "; only the frame (new conflicts):", sum(1 for c in coll if c["stock_base_mm"] >= 2.0))
new = [c for c in coll if c["stock_base_mm"] >= 2.0]
print("new-conflict poses (first 10):", new[:10])
json.dump(dict(frame_conflict_poses=dict(n_total=len(coll), n_only_frame=len(new), examples_only_frame=new[:20], examples_both=[c for c in coll if c["stock_base_mm"] < 2.0][:10]), static_base_parts_vs_frame=static_res, frame_voxel_volume_cm3=float(occ.sum() * H ** 3 / 1000), min_clearance_mujoco_moving_geoms=mn, min_clearance_by_body=by_body,
               printed_bracket_min_clearance_mm=min(cl_pan), printed_bracket_pan_at_min_deg=int(np.argmin(cl_pan) * 2), printed_bracket_clearance_vs_pan=cl_pan, tilted_bracket_min_clearance_mm=tilt, poses=len(Q)),
          open(RES / "frame_sweep.json", "w"), indent=1)
