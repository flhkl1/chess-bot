"""Render so101_long.xml in MuJoCo (ortho camera identical to the Blender one) -> group-2 visual meshes, flat colours + mask.
 python mj_render.py <gate_dir>   (reads gate_cams.json)"""
import sys, json, pathlib, numpy as np, mujoco
from PIL import Image
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import scene_build as sb
d0 = pathlib.Path(sys.argv[1]); cams = json.load(open(d0/"gate_cams.json"))
m, d = sb.load(); sb.fk(m, d, sb.POSES["gate"])
for k, c in cams.items():
    t = np.array(c["target"]); az, el, dist = np.radians(c["az"]), np.radians(c["el"]), c["dist"]
    eye = t+dist*np.array([np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)]); fwd = (t-eye)/np.linalg.norm(t-eye)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right); up = np.cross(right, fwd)
    spec = mujoco.MjSpec.from_file(str(sb.ARMS/sb.RUN)); cam = spec.worldbody.add_camera(name="g", pos=[float(x) for x in eye], xyaxes=[float(x) for x in list(right)+list(up)], proj=mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC, fovy=float(c["ortho"]))
    spec.visual.global_.offwidth = 1200; spec.visual.global_.offheight = 1200
    mm = spec.compile(); dd = mujoco.MjData(mm); sb.fk(mm, dd, sb.POSES["gate"])
    r = mujoco.Renderer(mm, 1200, 1200); opt = mujoco.MjvOption(); opt.geomgroup[:] = [0, 0, 1, 0, 0, 0]
    r.update_scene(dd, camera="g", scene_option=opt); img = r.render(); r.enable_segmentation_rendering(); r.update_scene(dd, camera="g", scene_option=opt); seg = r.render()
    mask = seg[..., 1] > 0
    Image.fromarray(img).save(d0/f"mj_{k}.png"); Image.fromarray((mask*255).astype(np.uint8)).save(d0/f"mj_{k}_mask.png"); print(k, mask.sum())
