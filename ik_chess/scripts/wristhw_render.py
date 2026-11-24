"""Close-ups of the wrist-camera hardware (mount + camera module) on the short and long arms, and wrist-view frames under both poses (old kripner_fit | new hexnut_official).
Usage: python wristhw_render.py OUTDIR  (sets IK_WRIST_HW itself; the sha is printed for the log)."""
import os, sys, subprocess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np, mujoco, imageio.v3 as iio
from ik_chess import scene
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
print("sha", subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, cwd=Path(__file__).parent).stdout.strip())
Q = {"short": np.array([0.0, 0.2, 0.9, 0.9, 0.0, 0.3]), "long": np.array([0.0, -0.3, 0.9, 0.9, 0.0, 0.3])}


def build(arm, mount=None):
    os.environ["IK_WRIST_HW"] = "1"
    os.environ.pop("IK_WRIST_MOUNT", None)
    if mount:
        os.environ["IK_WRIST_MOUNT"] = mount
    m, meta = scene.build(arm=arm, cam_w=640, cam_h=360)
    d = mujoco.MjData(m)
    for a, q in zip(meta["robots"][0]["qadr"], Q[arm]):
        d.qpos[a] = q
    mujoco.mj_forward(m, d)
    return m, d, meta


def shot(m, d, look, az, el, dist, w=960, h=720):
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat, cam.azimuth, cam.elevation, cam.distance = look, az, el, dist
    r = mujoco.Renderer(m, h, w); r.update_scene(d, camera=cam); im = r.render().copy(); r.close(); return im


for arm in ("short", "long"):
    m, d, meta = build(arm)
    gb = m.body("r0_gripper").id
    mid = d.xpos[gb] + d.xmat[gb].reshape(3, 3) @ np.array([-0.025, 0.045, -0.02])     # roughly the housing
    for i, (az, el, dist) in enumerate(((100, -10, 0.16), (200, -15, 0.16), (150, 25, 0.16), (60, -5, 0.30))):
        iio.imwrite(out / f"hw_{arm}_{i}.png", shot(m, d, mid, az, el, dist))
    ims = []
    for mt in ("kripner_fit", "hexnut_official"):
        m2, d2, meta2 = build(arm, mt)
        r = mujoco.Renderer(m2, 360, 640); r.update_scene(d2, camera="r0_wrist"); ims.append(r.render().copy()); r.close()
    iio.imwrite(out / f"wrist_{arm}_old_vs_new.png", np.concatenate(ims, 1))
