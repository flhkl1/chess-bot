"""Profile play_game.py: wall time split into mj_step / render (update_scene+render) / other, plus cProfile top.
python scripts/profile_game.py OUT.json -- <play_game.py args>     (set MUJOCO_GL=osmesa|egl; run through dibs)"""
import cProfile, json, pstats, sys, time
from collections import defaultdict
from pathlib import Path
import mujoco

T = defaultdict(float)
N = defaultdict(int)


def timed(obj, name, key):
    f = getattr(obj, name)

    def g(*a, **k):
        t = time.perf_counter()
        try:
            return f(*a, **k)
        finally:
            T[key] += time.perf_counter() - t
            N[key] += 1
    setattr(obj, name, g)


for fn in ("mj_step", "mj_forward", "mj_step1", "mj_step2"):
    if hasattr(mujoco, fn):
        timed(mujoco, fn, fn)
timed(mujoco.Renderer, "render", "render")
timed(mujoco.Renderer, "update_scene", "update_scene")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import play_game

out = sys.argv[1]
sys.argv = ["play_game.py"] + sys.argv[sys.argv.index("--") + 1:]
pr = cProfile.Profile()
t0 = time.perf_counter()
pr.enable()
play_game.main()
pr.disable()
wall = time.perf_counter() - t0
st = pstats.Stats(pr)
top = sorted(((v[3], k) for k, v in st.stats.items()), reverse=True)[:40]
json.dump(dict(wall=wall, T=T, N=N, top=[(f"{k[0].split('/')[-1]}:{k[1]}:{k[2]}", c) for c, k in top]), open(out, "w"), indent=1)
print("WALL", wall, dict(T), dict(N))
