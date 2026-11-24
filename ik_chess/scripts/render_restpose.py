"""1080p stills of parked arms from three angles (+ the overhead camera view): python scripts/render_restpose.py OUT_PREFIX ARM SQUARE BORDER NAME=q0,q1,q2,q3 ... [--both NAME=q...]
Each pose argument is  label=pan,lift,elbow,wrist  applied to BOTH robots (robot 1 uses the second pose if given as label=a|b, each a,b,c,d).
Run with MUJOCO_GL=egl through dibs (--vram 1G). Writes OUT_PREFIX_<label>_<view>.png."""
import sys
from pathlib import Path

import cv2
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import restpose as R      # noqa: E402

VIEWS = {   # name: (azimuth, elevation, distance) around the board centre (free camera); 'overhead' is the scene camera
    "front": (90, -46, 1.25),
    "side": (0, -32, 1.30),
    "high": (35, -48, 1.20),
}


def render_pose(w, qs, out_prefix, label, size=(1920, 1080), views=("front", "side", "high", "overhead")):
    m = w.m
    m.vis.global_.offwidth = max(m.vis.global_.offwidth, size[0])
    m.vis.global_.offheight = max(m.vis.global_.offheight, size[1])
    m.vis.quality.offsamples = 8
    m.vis.quality.shadowsize = 8192
    m.light_castshadow[:] = 1
    r = mujoco.Renderer(m, size[1], size[0])
    R.set_poses(w, qs)
    for k, rb in enumerate(w.meta["robots"]):
        print(f"{label} robot {k}: TCP z {1000*w.d.site_xpos[rb['site']][2]:.0f} mm, elbow z {1000*w.d.xpos[w.m.body(rb['prefix'] + 'lower_arm').id][2]:.0f} mm (lower_arm origin), highest point {1000*R.height(R.Geo(w), k):.0f} mm", flush=True)
    c = np.array([w.L.center[0], w.L.center[1], 0.15])
    paths = []
    for v in views:
        if v == "overhead":
            r.update_scene(w.d, camera="overhead")
        else:
            az, el, dist = VIEWS[v]
            cam = mujoco.MjvCamera()
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            cam.lookat[:] = c
            cam.azimuth, cam.elevation, cam.distance = az, el, dist
            r.update_scene(w.d, camera=cam)
        img = r.render()
        p = f"{out_prefix}_{label}_{v}.png"
        cv2.imwrite(p, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        paths.append(p)
    r.close()
    return paths


def parse(s):
    lab, qq = s.split("=")
    parts = [np.array([float(x) for x in p.split(",")]) for p in qq.split("|")]
    qs = [np.concatenate([p, [0.0, 0.3]]) for p in parts]
    return lab, (qs * 2)[:2] if len(qs) == 1 else qs


if __name__ == "__main__":
    out, arm, sq, bd = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
    w = R.make_world(arm, sq, bd)
    for s in sys.argv[5:]:
        lab, qs = parse(s)
        print(render_pose(w, qs, out, lab))
