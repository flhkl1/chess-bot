"""Profile one render chunk of render_trace: scene update / spring+clock geoms / GL draw / readback / composite / encode.
python scripts/profile_render.py TRACE.npz OUT.mp4 START NFRAMES [interp]      (MUJOCO_GL=egl, through dibs)"""
import cProfile, pstats, sys, time
sys.path.insert(0, __import__("pathlib").Path(__file__).resolve().parents[1].as_posix())
from ik_chess import record

trace, out, a, n = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
interp = int(sys.argv[5]) if len(sys.argv) > 5 else 2
pr = cProfile.Profile()
t0 = time.perf_counter()
pr.enable()
record._render_chunk((trace, list(range(a, a + n)), out, "threeq", (1920, 1080), "overhead", 18, 25, True, interp))
pr.disable()
wall = time.perf_counter() - t0
print(f"WALL {wall:.2f}s for {n * interp} output frames = {wall / (n * interp) * 1000:.0f} ms/frame")
st = pstats.Stats(pr)
want = ("build", "__init__", "frame", "mj_forward", "apply", "update_scene", "draw", "mjr_render", "mjr_readPixels", "putText", "rectangle", "write", "close", "waitpid", "tobytes", "copy")
print("--- selected cumulative (s) ---")
for k, v in sorted(st.stats.items(), key=lambda kv: -kv[1][3]):
    if k[2].split(":")[-1].strip("<>").split(" ")[-1] in want and v[3] > 0.05:
        print(f"{v[3]:8.2f}s cum {v[2]:8.2f}s tot n={v[0]:6d} {k[0].split('/')[-1]}:{k[2]}")
print("--- top by tottime ---")
rows = sorted(st.stats.items(), key=lambda kv: -kv[1][2])[:18]
for k, v in rows:
    print(f"{v[2]:8.2f}s tot {v[3]:8.2f}s cum  n={v[0]:7d}  {k[0].split('/')[-1]}:{k[2]}")
