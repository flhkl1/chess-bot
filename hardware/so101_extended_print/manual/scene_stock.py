"""The STOCK follower (so101_stock.xml, the arm you take apart): same format as scene.json.  python scene_stock.py"""
import json, pathlib, sys, numpy as np, mujoco
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import scene_build as sb
FULL = sb.FULL
m = mujoco.MjModel.from_xml_path(str(sb.ARMS/"so101_stock.xml")); d = mujoco.MjData(m)
ROLE = dict(sb.MESH_ROLE); ROLE.update({"rotation_pitch_so101_v1": ("bracket_old", "old"), "upper_arm_so101_v1": ("upper_old", "old"), "under_arm_so101_v1": ("under_old", "old")})
parts = []; geoms = []
for g in range(m.ngeom):
    if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2: continue
    mid = m.geom_dataid[g]; Rm = np.zeros(9); mujoco.mju_quat2Mat(Rm, m.mesh_quat[mid]); Rm = Rm.reshape(3, 3)
    Rg = np.zeros(9); mujoco.mju_quat2Mat(Rg, m.geom_quat[g]); Tmesh = sb.T4(Rm.T, -Rm.T@(m.mesh_pos[mid]*1000))
    Tl = sb.T4(Rg, m.geom_pos[g]*1000)@Tmesh; b = m.body(m.geom_bodyid[g]).name; mn = m.mesh(mid).name
    if mn.startswith("sts3215"): pid, cls = sb.SERVO_BY_BODY[b], "servo"
    else: pid, cls = ROLE[mn]
    parts.append(dict(id=pid, cls=cls, stl=str(FULL/(mn+".stl")), scale=1.0, body=b, Tl=Tl))
out = dict(parts=[{k: v for k, v in p.items() if k != "Tl"} for p in parts], poses={})
for pn, q in sb.POSES.items():
    sb.fk(m, d, q); M = {}
    for p in parts:
        bid = m.body(p["body"]).id; Tw = sb.T4(d.xmat[bid], d.xpos[bid]*1000)@p["Tl"]; Tw[:3, 3] /= 1000.0; M[p["id"]] = Tw.tolist()
    out["poses"][pn] = M
sb.fk(m, d, sb.POSES["zero"]); out["joint_axes"] = {j: dict(pos=d.xanchor[m.joint(j).id].tolist(), axis=d.xaxis[m.joint(j).id].tolist()) for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")}
json.dump(out, open(pathlib.Path(__file__).parent/"scene_stock.json", "w"), indent=1); print([p["id"] for p in parts])
