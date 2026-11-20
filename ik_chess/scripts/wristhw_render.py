"""Close-ups of the wrist-camera hardware (mount + camera module) on the short and long arms, plus wrist-view frames under both poses.
Usage: IK_WRIST_HW=1 python wristhw_render.py OUTDIR   (runs both poses itself by rebuilding with IK_WRIST_MOUNT)."""
import os, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np, mujoco, imageio.v3 as iio
from ik_chess import scene, geometry
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
POSE = {"rest": [0.0, -0.9, 1.0, 1.0, 0.0, 0.3]}   # a hover-ish pose; overwritten below


def render(m, d, cam, w=960, h=720):
    r = mujoco.Renderer(m, h, w); r.update_scene(d, camera=cam); im = r.render().copy(); r.close(); return im


def closeup(m, d, body, az, el, dist, name):
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat = d.xpos[m.body(body).id] + np.array([0, 0, 0.0]); cam.azimuth, cam.elevation, cam.distance = az, el, dist
    r = mujoco.Renderer(m, 720, 960); r.update_scene(d, camera=cam); im = r.render().copy(); r.close(); return im


for arm in ("short", "long"):
    os.environ["IK_WRIST_HW"] = "1"
    m, meta = scene.build(arm=arm, cam_w=640, cam_h=360)
    d = mujoco.MjData(m); rb = meta["robots"][0]
    q = np.array([0.0, 0.2, 0.9, 0.9, 0.0, 0.3]) if arm == "short" else np.array([0.0, -0.3, 0.9, 0.9, 0.0, 0.3])
    for a, qq in zip(rb["qadr"], q): d.qpos[a] = qq
    mujoco.mj_forward(m, d)
    gb = meta["robots"][0]["prefix"] + "gripper"
    for i, (az, el) in enumerate(((140, -20), (40, -15), (180, 30))):
        iio.imwrite(out / f"closeup_{arm}_{i}.png", closeup(m, d, gb, az, el, 0.28, arm))
