import sys, json, numpy as np, chess, mujoco, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import HOME_Q
from ik_chess.geometry import layout_for
from ik_chess.imaging import Occlusion
from ik_chess.world import SimWorld
arm, sq, bd = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
poses = json.loads(sys.argv[4]) if len(sys.argv) > 4 else None
L = layout_for(sq, arm, border=bd, two_robots=True); w = SimWorld(L, seed=3, arm=arm); w.setup(chess.Board())
occ = Occlusion(w)
for name, qs in (("HOME", [HOME_Q, HOME_Q]), ("imaging", poses)):
    if qs is None: continue
    for s, q in zip(w.servos, qs): s.set_pose(np.array(q))
    p, f = occ.measure(); print(name, "partly %.1f%% fully %.1f%%" % (p, f))
    r = mujoco.Renderer(w.m, 360, 640); r.update_scene(w.d, camera="overhead"); cv2.imwrite(f"/tmp/claude-1000/-home-andrew-berkeley-cs180-final-project/93ebb4cf-780a-4c32-a40b-8d5f6888dcbc/scratchpad/clockcheck/img_{name}.png", cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
