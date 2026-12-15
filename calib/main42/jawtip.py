"""The fixed jaw's tip for every recorded touch (calib/main42/touch_pts.jsonl): the lowest point of the fixed jaw's meshes (the
gripper body's wrist_roll_follower geoms) at the recorded joints, in the real robot frame (mm). Prints the tip - TCP offset too."""
import sys, json, numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import default_board_model
import mujoco
cfg = Config.load("calib/ik_real_long.json")
tw = Twin(cfg, default_board_model())
cl = tw.mo.cl; pm = cl.pm; d = mujoco.MjData(pm); d.qpos[:] = tw.w.d.qpos; rb = cl.rb
gids = []
for g in range(pm.ngeom):
    if pm.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
        continue
    mname = mujoco.mj_id2name(pm, mujoco.mjtObj.mjOBJ_MESH, pm.geom_dataid[g]) or ""
    if "wrist_roll_follower" in mname:
        gids.append(g)
assert gids, "no fixed-jaw meshes in the planning model"
def tip(q5):
    for a, v in zip(rb["qadr"][:5], np.asarray(q5, float)[:5]):
        d.qpos[a] = v
    mujoco.mj_kinematics(pm, d)
    pts = []
    for g in gids:
        m = pm.geom_dataid[g]; V = pm.mesh_vert[pm.mesh_vertadr[m]:pm.mesh_vertadr[m] + pm.mesh_vertnum[m]]
        pts.append(d.geom_xpos[g] + V @ d.geom_xmat[g].reshape(3, 3).T)
    P = np.vstack(pts)
    tcp = d.site_xpos[rb["site"]].copy()
    gb = pm.geom_bodyid[gids[0]]; wrist = d.xpos[gb].copy()                   # the fixed jaw's body origin (on the wrist-roll axis)
    a = tcp - wrist; a /= np.linalg.norm(a)                                  # the approach axis: wrist -> TCP
    s_ = (P - wrist) @ a
    slab = P[s_ >= s_.max() - 1.5]                                           # the jaw's end face: the last 1.5 mm along the approach
    u = np.cross(a, [0.0, 0.0, 1.0] if abs(a[2]) < 0.9 else [1.0, 0.0, 0.0]); u /= np.linalg.norm(u); v = np.cross(a, u)
    cu = (slab @ u).min() + (slab @ u).max(); cv = (slab @ v).min() + (slab @ v).max()
    c = 0.5 * cu * u + 0.5 * cv * v + (wrist @ a + s_.max()) * a          # end-face centre (u, v, a: an orthonormal basis)
    if globals().get("LOWEST"):
        return tw.from_scene(P[np.argmin(P[:, 2])]) * 1000.0
    return tw.from_scene(c) * 1000.0
src = sys.argv[1] if len(sys.argv) > 1 else "calib/main42/touch_pts.jsonl"
rows = [json.loads(l) for l in open(src) if l.strip()]
out = []
for r in rows:
    t = tip(r["q"][:5]); c = np.array(r["tcp_mm"])
    out.append(dict(label=r["label"], tip_mm=t.round(2).tolist(), tcp_mm=c.round(2).tolist()))
    print(f"{r['label']:>6}: fixed-jaw tip ({t[0]:7.1f}, {t[1]:7.1f}, {t[2]:6.1f})  TCP ({c[0]:7.1f}, {c[1]:7.1f}, {c[2]:6.1f})  tip-TCP {np.round(t - c, 1).tolist()}")
json.dump(out, open(src.replace(".jsonl", "_tips.json"), "w"), indent=1)
