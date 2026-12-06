"""1080p stills for the scenery / spring / clock deck from a saved trace (run via dibs with MUJOCO_GL=egl).
  python ik_chess/scripts/scene_stills.py TRACE.npz OUT_DIR"""
import pickle, sys
import cv2, mujoco, numpy as np
from ik_chess import scene, springviz, clock

z = np.load(sys.argv[1]); out = sys.argv[2]
meta = pickle.loads(z["meta"].tobytes())
m, _ = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
m.vis.global_.offwidth, m.vis.global_.offheight, m.vis.quality.offsamples, m.vis.quality.shadowsize = 1920, 1080, 8, 8192
d = mujoco.MjData(m); Q = z["q"]; L = meta["layout"]
r = mujoco.Renderer(m, 1080, 1920)
r.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = True
disp = clock.Display(m)
ja = m.joint("r0_shoulder_lift").qposadr[0]
lift = np.degrees(Q[:, ja])


def shot(name, cam, row=None):
    if row is not None:
        disp.apply(np.array(row, float))
    r.update_scene(d, camera=cam)
    springviz.draw(r.scene, m, d)
    cv2.imwrite(f"{out}/{name}.png", r.render()[:, :, ::-1])


def free(az, el, dist, look):
    c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat, c.distance, c.azimuth, c.elevation = look, dist, az, el
    return c


i = len(Q) // 2
d.qpos[:] = Q[i]; mujoco.mj_forward(m, d)
row = [1471.0, 1500.0, 1, 0, 0, 0, 0, 3]
shot("20_scenery_threeq", "threeq", row)
shot("21_scenery_overhead", "overhead", row)
shot("22_scenery_top", "top", row)
c0 = np.array([L.center[0], L.center[1], 0.1])
shot("23_scenery_backdrop_low", free(-20, 2, 1.6, c0), row)
shot("24_scenery_board_closeup", free(-35, -28, 0.55, np.array([L.center[0], L.center[1], 0.03])), row)
shot("30_clock_running", "clockcam", [1471, 1500, 1, 0, 0, 0, 0, 3])
shot("31_clock_low_time", "clockcam", [41.3, 612, 2, 0, 0, 0, 0, 20])
shot("32_clock_flag", "clockcam", [0, 188.5, 1, 1, 0, 0, 0, 24])
for tag, target in (("1_rest", -45), ("2_mid", 0), ("3_far", 40)):
    j = int(np.argmin(abs(lift - target)))
    d.qpos[:] = Q[j]; mujoco.mj_forward(m, d)
    A = d.site_xpos[m.site("r0_spring_base").id]; B = d.site_xpos[m.site("r0_spring_arm").id]
    n = d.xaxis[m.joint("r0_shoulder_lift").id]
    shot(f"10_spring_{tag}", free(float(np.degrees(np.arctan2(n[1], n[0]))) + 205, -12, 0.30, (A + B) / 2), row)
    print(tag, "lift %.1f" % lift[j], "tendon %.1f mm" % (d.ten_length[0] * 1000))
