"""Where does demo generation spend its time? Run from a patched tree: cd <tree> && PYTHONPATH=. MUJOCO_GL=egl python prof_gen.py
Times one episode's planning+physics (the pool worker's job), rendering both cameras for every frame, and AV1 encoding of rendered frames."""
import os, time
import av
import mujoco
import numpy as np
from chess.real.eval_schedule import generate
from chess.sim import collect as C, scene

C._init_worker()
sched = generate("hard", 3, 7000, "e4", scene.BOARD_POSE_JSON)
t = time.time(); r = C._run_episode((sched["trials"][0], "king", "expert", 7000)); t_phys = time.time() - t
n = len(r["qpos"])
model, meta = scene.build()
rend = mujoco.Renderer(model, height=360, width=640); d = mujoco.MjData(model)
imgs = []; t = time.time()
step = max(1, n // 100)
for i in range(0, n, step):
    d.qpos[:] = r["qpos"][i]; mujoco.mj_forward(model, d)
    for cam in ("wrist", "overhead"):
        rend.update_scene(d, camera=cam); imgs.append(rend.render().copy())
t_render = (time.time() - t) * step
t = time.time()
with av.open("/tmp/prof.mp4", "w") as c:
    s = c.add_stream("libsvtav1", rate=30); s.width, s.height, s.pix_fmt = 640, 360, "yuv420p"; s.options = {"crf": "30"}
    for im in imgs:
        for pk in s.encode(av.VideoFrame.from_ndarray(im, format="rgb24")): c.mux(pk)
    for pk in s.encode(): c.mux(pk)
t_enc = (time.time() - t) * step
print(f"GL={os.environ.get('MUJOCO_GL')} frames={n}  plan+physics {t_phys:.1f}s  render(2 cams) {t_render:.1f}s  AV1 encode(2 cams) {t_enc:.1f}s  (x {len(imgs)} sampled imgs scaled by {step})")
