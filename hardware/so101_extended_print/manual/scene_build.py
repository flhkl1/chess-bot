"""Build the assembled-arm scene description for the manual: every part with its STL (print / sim mesh), body, colour class, and
its world matrix (metres, z up) at named poses from MuJoCo FK of src/robot/arms/so101_long.xml.
New parts are the PRINTED STLs, registered by reg.py (bracket/upper arm: exact from the kit's world copies; forearm: ICP).
  python scene_build.py            -> scene.json (next to this file) + printed validation numbers"""
import numpy as np, trimesh, mujoco, json, pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).parent))
import reg
from scipy.spatial import cKDTree
HW, REPO, ARMS = reg.HW, reg.REPO, reg.ARMS
FULL = REPO/"ik_chess/ik_chess/assets/so101/assets"
POSES = {  # radians
    "zero": dict(shoulder_pan=0, shoulder_lift=0, elbow_flex=0, wrist_flex=0, wrist_roll=0, gripper=0.3),
    "ready": dict(shoulder_pan=0, shoulder_lift=-0.6796, elbow_flex=-0.4111, wrist_flex=1.6582, wrist_roll=0.0456, gripper=0.35),
    "hookup": dict(shoulder_pan=0, shoulder_lift=-0.785, elbow_flex=-0.4111, wrist_flex=1.6582, wrist_roll=0.0456, gripper=0.35),
    "clear55": dict(shoulder_pan=0, shoulder_lift=-0.9599, elbow_flex=1.658, wrist_flex=1.6582, wrist_roll=0.0456, gripper=0.35),
    "r_lift_back": dict(shoulder_pan=0, shoulder_lift=-1.047, elbow_flex=-0.4111, wrist_flex=1.6582, wrist_roll=0.0456, gripper=0.35),
    "r_lift_fwd": dict(shoulder_pan=0, shoulder_lift=1.047, elbow_flex=-0.4111, wrist_flex=1.6582, wrist_roll=0.0456, gripper=0.35),
    "r_elbow_fold": dict(shoulder_pan=0, shoulder_lift=0.0, elbow_flex=1.658, wrist_flex=0, wrist_roll=0, gripper=0.35),
    "r_elbow_open": dict(shoulder_pan=0, shoulder_lift=0.0, elbow_flex=-1.658, wrist_flex=0, wrist_roll=0, gripper=0.35),
    "r_wrist_up": dict(shoulder_pan=0, shoulder_lift=0.0, elbow_flex=0.0, wrist_flex=1.658, wrist_roll=0, gripper=0.35),
    "r_wrist_down": dict(shoulder_pan=0, shoulder_lift=0.0, elbow_flex=0.0, wrist_flex=-1.658, wrist_roll=0, gripper=0.35),
    "gate": dict(shoulder_pan=0.35, shoulder_lift=0.2, elbow_flex=-0.9, wrist_flex=0.8, wrist_roll=0.4, gripper=0.5),
}
NEW, REUSED, SERVO = "new", "reused", "servo"
MESH_ROLE = {  # sim mesh name -> (part id, class, full-res stl)
    "base_motor_holder_so101_v1": ("base_motor_holder", REUSED), "base_so101_v2": ("base", REUSED),
    "motor_holder_so101_base_v1": ("motor_holder_base", REUSED), "waveshare_mounting_plate_so101_v2": ("waveshare_plate", REUSED),
    "motor_holder_so101_wrist_v1": ("motor_holder_wrist", REUSED), "wrist_roll_pitch_so101_v2": ("wrist_roll_pitch", REUSED),
    "wrist_roll_follower_so101_v1": ("wrist_roll_follower", REUSED), "moving_jaw_so101_v1": ("moving_jaw", REUSED),
}
SERVO_BY_BODY = {"base": "motor1", "shoulder": "motor2", "upper_arm": "motor3", "lower_arm": "motor4", "wrist": "motor5", "gripper": "motor6"}
RUN = "so101_long.xml"
BASE_HOOK = (-40.8, -18.3, 156.6); ARM_HOOK = (44.2, -18.3, 174.6)   # kit world frame (tools/build_spring_anchors.py)

def load():
    m = mujoco.MjModel.from_xml_path(str(ARMS/RUN)); d = mujoco.MjData(m); return m, d
def fk(m, d, q):
    d.qpos[:] = 0
    for j, v in q.items(): d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)
def T4(R, p): T = np.eye(4); T[:3, :3] = np.asarray(R).reshape(3, 3); T[:3, 3] = p; return T

def build():
    m, d = load(); fk(m, d, POSES["zero"])
    geoms = []   # visual mesh geoms (group 2)
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2: continue
        bid = m.geom_bodyid[g]; mname = m.mesh(m.geom_dataid[g]).name; bname = m.body(bid).name
        Tg_body = T4(np.zeros(9)+np.eye(3).reshape(9), 0)  # placeholder
        Rg = np.zeros(9); mujoco.mju_quat2Mat(Rg, m.geom_quat[g])
        # MuJoCo re-centres every mesh on its inertial frame at compile time and folds that into geom_pos/quat: undo it to get RAW-STL-vertex -> body
        mid = m.geom_dataid[g]; Rm = np.zeros(9); mujoco.mju_quat2Mat(Rm, m.mesh_quat[mid]); Rm = Rm.reshape(3, 3)
        Tmesh = T4(Rm.T, -Rm.T@(m.mesh_pos[mid]*1000))
        geoms.append(dict(g=g, body=bname, bid=int(bid), mesh=mname, Tg_body=T4(Rg, m.geom_pos[g]*1000)@Tmesh))
    parts = []; report = {}
    new_world = {n: trimesh.load(HW/f"stl/springs/world/{f}", force="mesh") for n, f in
                 (("bracket", "Rotation_Pitch_SO101_springpost_world.stl"), ("upper_arm", "Upper_arm_SO101_plus140_spring_world.stl"))}
    new_print = {"bracket": trimesh.load(HW/"stl/springs/Rotation_Pitch_SO101_springpost.stl", force="mesh"),
                 "upper_arm": trimesh.load(HW/"stl/long_arm/Upper_arm_SO101_plus140_spring.stl", force="mesh")}
    P_STL = {"bracket": HW/"stl/springs/Rotation_Pitch_SO101_springpost.stl", "upper_arm": HW/"stl/long_arm/Upper_arm_SO101_plus140_spring.stl"}
    Tb0 = {b: T4(d.xmat[m.body(b).id], d.xpos[m.body(b).id]*1000) for b in ("shoulder", "upper_arm", "lower_arm")}
    for G in geoms:
        mn, b = G["mesh"], G["body"]
        if mn.startswith("sts3215"):
            pid, cls, stl, scale = SERVO_BY_BODY[b], SERVO, FULL/(mn+".stl"), 1000.0; Tlocal = G["Tg_body"]
        elif mn in ("rotation_pitch_so101_v1", "upper_arm_so101_v1"):
            key = "bracket" if mn.startswith("rotation") else "upper_arm"
            P, W = new_print[key], new_world[key]
            Tw = reg.kabsch(P.vertices, W.vertices)   # print -> the kit's own world frame (exact; used only to carry the hook points)
            report[key+"_kabsch_maxerr_mm"] = float(np.abs((P.vertices@Tw[:3, :3].T+Tw[:3, 3])-W.vertices).max())
            # print -> kit world -> upstream stock local frame -> sim mesh frame (stock upstream STL vs the sim's stock mesh by ICP)
            Fj = json.load(open(HW/"tools/spring_frames.json")); Tup = np.array(Fj["rotation_pitch_local_to_world" if key == "bracket" else "upper_arm_stock_local_to_world"])
            up = HW/"upstream/SO-ARM100/STL/SO101/Individual"/("Rotation_Pitch_SO101.stl" if key == "bracket" else "Upper_arm_SO101.stl")
            simstl = ARMS/"assets"/("rotation_pitch_so101_v1_lp.stl" if key == "bracket" else "upper_arm_so101_v1_lp.stl")
            Tus, e, med = reg.register_print_to_sim(up, simstl); report[key+"_stock_upstream_to_sim_icp_mean_mm"] = e
            Tp = Tus@np.linalg.inv(Tup)@Tw
            pid, cls, stl, scale = key, NEW, P_STL[key], 1.0
            Tlocal = G["Tg_body"]@Tp
            hook = np.array(BASE_HOOK if key == "bracket" else ARM_HOOK, float)
            report[key+"_hook_print_mm"] = (np.linalg.inv(Tw)@np.r_[hook, 1])[:3].tolist()
            report[key+"_ypin_print_dir"] = (np.linalg.inv(Tw)[:3, :3]@np.array([0, 1.0, 0])).tolist()
        elif mn == "under_arm_so101_v1":
            Tp, e, med = reg.register_print_to_sim(HW/"stl/long_arm/Under_arm_SO101_plus150.stl", ARMS/"assets/under_arm_so101_v1_ext150_lp.stl")
            report["forearm_icp_mean_mm"] = e
            pid, cls, stl, scale = "under_arm", NEW, HW/"stl/long_arm/Under_arm_SO101_plus150.stl", 1.0
            Tlocal = G["Tg_body"]@Tp
        else:
            pid, cls = MESH_ROLE[mn]; stl, scale = FULL/(mn.replace("_v1", "_v1") + ".stl"), 1000.0; Tlocal = G["Tg_body"]
            if not stl.exists(): stl = ARMS/"assets"/(mn+"_lp.stl")
        parts.append(dict(id=pid, cls=cls, stl=str(stl), scale=scale/1000.0, body=b, Tlocal=Tlocal.tolist()))
    # world matrices (metres) per pose
    out = dict(parts=[{k: v for k, v in p.items() if k != "Tlocal"} for p in parts], poses={}, report=report)
    for pn, q in POSES.items():
        fk(m, d, q); Mw = {}
        for p in parts:
            bid = m.body(p["body"]).id; Tb = T4(d.xmat[bid], d.xpos[bid]*1000)
            Tw = Tb@np.array(p["Tlocal"]); Tw[:3, 3] /= 1000.0; Tw[:3, :3] = Tw[:3, :3]; Mw[p["id"]] = Tw.tolist()   # translation in m; STL scale folded by `scale`
        out["poses"][pn] = Mw
    out["joint_axes"] = {}
    fk(m, d, POSES["zero"])
    for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"):
        jid = m.joint(j).id; out["joint_axes"][j] = dict(pos=(d.xanchor[jid]).tolist(), axis=d.xaxis[jid].tolist())
    return out

if __name__ == "__main__":
    o = build(); json.dump(o, open(pathlib.Path(__file__).parent/"scene.json", "w"), indent=1)
    print(json.dumps(o["report"], indent=1)); print([ (p["id"], p["cls"], pathlib.Path(p["stl"]).name) for p in o["parts"]])
