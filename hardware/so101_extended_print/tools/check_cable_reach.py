"""Does a 300 mm plug-to-plug STS3215 cable reach on the two long hops (servo 2 shoulder_lift -> servo 3 elbow, servo 3 -> servo 4 wrist_flex)?
Socket positions come from the full-resolution STS3215 mesh (ik_chess/.../sts3215_03a_v1.stl): the two 3-pin sockets are on the -z face of the servo, x = -1.5 mm, y = +-5.5 mm, pins visible
from -z.  Servo poses come from src/robot/arms/so101_long.xml (+140/+150) over shoulder_lift -55..100 and elbow_flex -95..95 deg.
Lengths: straight = socket to socket; routed = 10 mm straight stub out of each socket along its normal (plug body and bend radius) and a straight run between the stub ends.
Link channels, strain relief and the exact meaning of "300 mm" in the listing are NOT modelled.   usage: check_cable_reach.py"""
import pathlib, numpy as np, mujoco
REPO = pathlib.Path(__file__).resolve().parents[3]
m = mujoco.MjModel.from_xml_path(str(REPO / "src/robot/arms/so101_long.xml")); d = mujoco.MjData(m); jq = lambda n: m.joint(n).qposadr[0]
G = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]): g for g in range(m.ngeom)
     if m.geom_group[g] == 3 and mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]) == "sts3215_03a_v1"}
SOCK, NORM, STUB, SLACK = np.array([-1.5, 5.5, -19.4]), np.array([0, 0, -1.0]), 10.0, (10.0, 15.0)
def sk(g): R = d.geom_xmat[g].reshape(3, 3); return SOCK @ R.T + d.geom_xpos[g] * 1000, NORM @ R.T
for name, a, b, jn, rng in (("servo 2 -> 3 (crosses shoulder_lift)", "shoulder", "upper_arm", "shoulder_lift", range(-55, 101, 5)), ("servo 3 -> 4 (crosses elbow_flex)", "upper_arm", "lower_arm", "elbow_flex", range(-95, 96, 5))):
    rows = []
    for q in rng:
        d.qpos[:] = 0; d.qpos[jq(jn)] = np.radians(q); mujoco.mj_forward(m, d); pa, na = sk(G[a]); pb, nb = sk(G[b])
        rows.append((q, np.linalg.norm(pb - pa), 2 * STUB + np.linalg.norm(pb + STUB * nb - pa - STUB * na)))
    r = np.array(rows); s, rt = r[:, 1].max(), r[:, 2].max()
    print(f"{name}: straight socket-to-socket max {s:.0f} mm at q={r[r[:,1].argmax(),0]:.0f}; routed (10 mm stubs) max {rt:.0f} mm at q={r[r[:,2].argmax(),0]:.0f}")
    for sl in SLACK: print(f"   slack {sl:.0f} mm: margin of a 300 mm cable = {300 - s - sl:+.0f} mm (straight), {300 - rt - sl:+.0f} mm (routed)")
