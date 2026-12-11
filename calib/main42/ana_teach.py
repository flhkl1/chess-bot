"""Why the grabs miss (main 2026-12-06): the arm HELD its open jaws at the e4 grip pose under torque (teach, 23:27; stills teach_e4_*.png).
Project into the side camera: e4's physical centre (where the planner wants the pawn), the arm MODEL's fixed and moving jaw tips at the
measured joints, and find the REAL jaw tips (blue / orange tape) in the photo. Everything with the board model + extrinsics of that time."""
import sys, json, glob, numpy as np, cv2, mujoco
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json")
BM = "calib/main42/board_model_long.pretouch.json"; EX = "calib/main42/extrinsics_long.pretouch.json"
tw = Twin(cfg, load_model(BM))
bm = json.load(open(BM)); o, fd, rd, n = (np.array(bm[k], float) for k in ("origin_mm", "files_dir", "ranks_dir", "normal")); SQ = bm["square_mm"]
cam = next(c for c in json.load(open(EX)) if c["name"] == "diagonal"); K = np.array(cam["K"]); Tcr = np.linalg.inv(np.array(cam["T_rc"]))
proj = lambda X: (lambda x: x[:2] / x[2])(K @ (Tcr[:3, :3] @ np.asarray(X, float) + Tcr[:3, 3]))
rows = [json.loads(l) for l in open("runs/20261205_232728/joints.jsonl")]
q = np.array(rows[-1]["meas"], float); qc = np.array(rows[-1]["cmd"], float)
print("held pose meas (deg):", np.round(np.degrees(q), 1).tolist(), " cmd-meas (deg):", np.round(np.degrees(qc - q), 2).tolist())
cl = tw.mo.cl; pm = cl.pm; d = mujoco.MjData(pm); d.qpos[:] = tw.w.d.qpos; rb = cl.rb
jn = [mujoco.mj_id2name(pm, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(pm.njnt)]
gj = next(j for j, nm in enumerate(jn) if nm and "gripper" in nm)
def geoms(key):
    return [g for g in range(pm.ngeom) if pm.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and key in (mujoco.mj_id2name(pm, mujoco.mjtObj.mjOBJ_MESH, pm.geom_dataid[g]) or "")]
GF, GM = geoms("wrist_roll_follower"), geoms("moving_jaw")
def tips(qq):
    for a, v in zip(rb["qadr"][:5], qq[:5]):
        d.qpos[a] = v
    d.qpos[pm.jnt_qposadr[gj]] = qq[5]
    mujoco.mj_kinematics(pm, d)
    tcp = d.site_xpos[rb["site"]].copy(); wrist = d.xpos[pm.geom_bodyid[GF[0]]].copy(); a = tcp - wrist; a /= np.linalg.norm(a)
    out = {}
    for name, G in (("fixed", GF), ("moving", GM)):
        P = np.vstack([d.geom_xpos[g] + pm.mesh_vert[pm.mesh_vertadr[pm.geom_dataid[g]]:pm.mesh_vertadr[pm.geom_dataid[g]] + pm.mesh_vertnum[pm.geom_dataid[g]]] @ d.geom_xmat[g].reshape(3, 3).T for g in G])
        s = P @ a; slab = P[s >= s.max() - 1.5]
        out[name] = tw.from_scene(slab.mean(0)) * 1000.0
    out["tcp"] = tw.from_scene(tcp) * 1000.0
    return out
T = tips(q)
bc = lambda X: np.array([(X - o) @ fd, (X - o) @ rd, (X - o) @ n])
e4 = o + 4.5 * SQ * fd + 3.5 * SQ * rd
print("gripper joint (deg) meas", round(np.degrees(q[5]), 1), "| jnt names with gripper:", [nm for nm in jn if nm and "grip" in nm])
for k in ("fixed", "moving", "tcp"):
    b = bc(T[k]); print(f"MODEL {k:6s} tip: board ({b[0]:.1f}, {b[1]:.1f}) mm, {b[2]:.1f} mm over the board -> from e4 centre: files {b[0] - 4.5 * SQ:+.1f}, ranks {b[1] - 3.5 * SQ:+.1f}")
img = cv2.imread("calib/main42/teach_e4_diagonal.png"); vis = img.copy()
for df in np.arange(-20, 21, 5):
    for dr in np.arange(-20, 21, 5):
        cv2.circle(vis, tuple(int(v) for v in proj(e4 + df * fd + dr * rd)), 1, (0, 255, 0), -1)
cv2.drawMarker(vis, tuple(int(v) for v in proj(e4)), (255, 0, 255), cv2.MARKER_CROSS, 14, 2)
for k, col in (("fixed", (255, 80, 0)), ("moving", (0, 140, 255))):
    cv2.circle(vis, tuple(int(v) for v in proj(T[k])), 7, col, 2)
# the real tape: blue and orange blobs near the projected model tips; their lowest points in the image
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
c0 = proj(T["tcp"]).astype(int); x0, y0 = max(0, c0[0] - 140), max(0, c0[1] - 160)
win = hsv[y0:c0[1] + 120, x0:c0[0] + 140]
for name, lo, hi, col in (("blue", (95, 90, 40), (130, 255, 255), (255, 0, 0)), ("orange", (3, 110, 110), (22, 255, 255), (0, 90, 255))):
    m = cv2.inRange(win, np.array(lo), np.array(hi)); m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    nl, lab, st, ce = cv2.connectedComponentsWithStats(m)
    if nl < 2:
        print("REAL", name, "tape: not found"); continue
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA])); ys, xs = np.nonzero(lab == k)
    i = np.argmax(ys); tip_px = np.array([xs[i] + x0, ys[i] + y0], float)
    cv2.drawMarker(vis, tuple(int(v) for v in tip_px), col, cv2.MARKER_TRIANGLE_UP, 12, 2)
    # back-project onto the horizontal plane at the model tip height
    Rcr, tcr = Tcr[:3, :3], Tcr[:3, 3]; C = -Rcr.T @ tcr; ray = Rcr.T @ (np.linalg.inv(K) @ np.r_[tip_px, 1.0])
    zt = (T["fixed"] if name == "blue" else T["moving"]); s_ = (n @ (zt - C)) / (n @ ray); X = C + s_ * ray; b = bc(X)
    print(f"REAL  {name:6s} tape lowest point px {tip_px.astype(int).tolist()} ({st[k, cv2.CC_STAT_AREA]} px blob) -> board ({b[0]:.1f}, {b[1]:.1f}) "
          f"at the model tip height: from e4 centre files {b[0] - 4.5 * SQ:+.1f}, ranks {b[1] - 3.5 * SQ:+.1f}")
cv2.imwrite("calib/main42/ana_teach_side.jpg", vis)
c = proj(T["tcp"]).astype(int)
cv2.imwrite("calib/main42/ana_teach_side_zoom.jpg", cv2.resize(vis[max(0, c[1] - 110):c[1] + 90, max(0, c[0] - 110):c[0] + 110], None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC))
