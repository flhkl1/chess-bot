"""Clearance of the spring anchors against the arm model (so101_ext125.xml from PR #44) over the shoulder_lift / elbow range.
base anchor (column + pin, rigid on the shoulder bracket)  vs  upper arm, forearm, wrist, gripper collision meshes;
arm hook posts (rigid on the upper arm)  vs  the shoulder bracket, lift servo, motor holder, base.
Assumes the pan-rotating shoulder part and the arm turn together, so pan does not change the relative pose.
usage: check_anchor_clearance.py <path to so101_ext125.xml>"""
import sys, pathlib, numpy as np, trimesh, mujoco
ROOT = pathlib.Path(__file__).resolve().parents[1]
m = mujoco.MjModel.from_xml_path(sys.argv[1]); d = mujoco.MjData(m)
base_feat = trimesh.load(ROOT/"stl/springs/world/base_anchor_features_world.stl"); post_feat = trimesh.load(ROOT/"stl/springs/world/arm_hook_posts_world.stl")
BP, _ = trimesh.sample.sample_surface(base_feat, 1500); PP, _ = trimesh.sample.sample_surface(post_feat, 1500)
def geom_mesh(g):
    mid = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid]+m.mesh_vertnum[mid]].reshape(-1, 3)
    f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid]+m.mesh_facenum[mid]]; R = d.geom_xmat[g].reshape(3, 3)
    return trimesh.Trimesh((v @ R.T + d.geom_xpos[g]) * 1000, f, process=False)
def bodies():
    out = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_contype[g] != 1: continue
        out.setdefault(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]), []).append(g)
    return out
B = bodies(); jq = lambda n: m.joint(n).qposadr[0]
rows = []; worst = {}; per_q = {}
for q1 in np.arange(-75, 61, 5):
    for q3 in (-90, -45, 0, 90):
        d.qpos[:] = 0; d.qpos[jq("shoulder_lift")] = np.radians(q1); d.qpos[jq("elbow_flex")] = np.radians(q3); mujoco.mj_forward(m, d)
        # base anchor vs moving arm links
        for body in ("upper_arm", "lower_arm"):
            for g in B.get(body, []):
                mesh = geom_mesh(g); dmin = float(trimesh.proximity.closest_point(mesh, BP)[1].min())   # unsigned surface distance (0 = touching)
                k = ("base anchor", body); per_q[(body, q1)] = min(per_q.get((body, q1), 1e9), dmin)
                if k not in worst or dmin < worst[k][0]: worst[k] = (dmin, q1, q3)
        # arm posts vs static shoulder parts
        for body in ("shoulder", "base"):
            for g in B.get(body, []):
                mesh = geom_mesh(g); dmin = float(trimesh.proximity.closest_point(mesh, PP)[1].min())
                k = ("arm posts", body)
                if k not in worst or dmin < worst[k][0]: worst[k] = (dmin, q1, q3)
print("minimum surface distance (mm; 0 = touching; the low-poly collision meshes are not watertight, so penetration cannot be told apart) over shoulder_lift -100..100 deg, elbow -95..95 deg:")
for k, (dmin, q1, q3) in sorted(worst.items(), key=lambda kv: kv[1][0]): print(f"  {k[0]:12s} vs {k[1]:22s}: {dmin:7.1f} mm at q_lift={q1:4.0f}, q_elbow={q3:4.0f}")

print("base anchor (strut + pin) distance to the arm plates, minimum over the elbow angles, by shoulder_lift (deg):")
for body in ("upper_arm", "lower_arm"):
    print("  ", body, "  ".join(f"{int(q)}:{per_q[(body, q)]:.0f}" for q in sorted({k[1] for k in per_q if k[0] == body})))
