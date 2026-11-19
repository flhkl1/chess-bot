"""Close-up stills of the long arm's shoulder spring at three lift poses (folded rest, mid, far reach) from a saved trace. Run via dibs, MUJOCO_GL=egl.
  python ik_chess/scripts/spring_stills.py TRACE.npz OUT_DIR"""
import pickle, sys
import cv2, mujoco, numpy as np
from ik_chess import scene, springviz

z = np.load(sys.argv[1]); out = sys.argv[2]
meta = pickle.loads(z["meta"].tobytes())
m, _ = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
m.vis.global_.offwidth, m.vis.global_.offheight, m.vis.quality.offsamples = 1920, 1080, 8
d = mujoco.MjData(m); Q = z["q"]
ja = m.joint("r0_shoulder_lift").qposadr[0]
lift = np.degrees(Q[:, ja])
r = mujoco.Renderer(m, 1080, 1920)
for tag, target in (("1_rest", -45), ("2_mid", 0), ("3_far", 40)):
    i = int(np.argmin(abs(lift - target)))
    d.qpos[:] = Q[i]; mujoco.mj_forward(m, d)
    A = d.site_xpos[m.site("r0_spring_base").id]; B = d.site_xpos[m.site("r0_spring_arm").id]
    n = d.xaxis[m.joint("r0_shoulder_lift").id]
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat = (A + B) / 2; cam.distance = 0.30
    cam.azimuth = float(np.degrees(np.arctan2(n[1], n[0]))) + 180 + 25; cam.elevation = -12
    r.update_scene(d, camera=cam); springviz.draw(r.scene, m, d)
    cv2.imwrite(f"{out}/spring_{tag}.png", r.render()[:, :, ::-1])
    print(tag, "lift %.1f deg" % lift[i], "tendon %.1f mm" % (d.ten_length[0] * 1000))
