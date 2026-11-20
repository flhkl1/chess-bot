"""(1) wrist frames from a real hover pose (TCP 100 mm above a square, tilt 0), old kripner_fit | new hexnut_official, short and long arm;
(2) does the housing hide squares in the overhead and diagonal views? Occlusion (imaging.Occlusion) with ALL arm geoms and with the housing geoms only, parked pose and hover poses.
Usage: python wristhw_open_items.py OUTDIR   (sets IK_WRIST_HW itself)"""
import os, sys, subprocess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np, mujoco, imageio.v3 as iio
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess import imaging
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
print("sha", subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, cwd=Path(__file__).parent).stdout.strip(), flush=True)
SEEDS = [np.array([0.0, -0.3, 0.9, 1.0, 0.0]), np.array([0.0, 0.2, 0.6, 1.0, 0.0]), np.array([0.0, 0.5, 0.3, 1.0, 0.0])]


def world(arm, hw, mount=None):
    os.environ["IK_WRIST_HW"] = "1" if hw else "0"
    os.environ.pop("IK_WRIST_MOUNT", None)
    if mount:
        os.environ["IK_WRIST_MOUNT"] = mount
    L = layout_for(0.057, arm, two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=1, arm=arm)
    w.reset_arms()
    return w


def hover_q(w, k, sq, h=0.10):
    p = w.L.square_xyz(sq) + np.array([0, 0, h])
    best = None
    for s in SEEDS:
        q5, e, te, he = w.kins[k].solve(p, 0.0, 0.0, s, iters=80)
        if best is None or e < best[1]:
            best = (q5, e)
    return best


def set_q(w, k, q5, grip=0.3):
    rb = w.meta["robots"][k]
    for a, v in zip(rb["qadr"], list(q5) + [grip]):
        w.d.qpos[a] = v
    mujoco.mj_forward(w.m, w.d)


# ---- (1) wrist frames ----
for arm in ("short", "long"):
    ims = []
    for mt in ("kripner_fit", "hexnut_official"):
        w = world(arm, True, mt)
        best = None
        for k in (0, 1):
            for sq in ("e2", "d7", "e4"):
                q5, e = hover_q(w, k, sq)
                if best is None or e < best[0]:
                    best = (e, k, sq, q5)
        e, k, sq, q5 = best
        set_q(w, k, q5)
        r = mujoco.Renderer(w.m, 360, 640); r.update_scene(w.d, camera=f"r{k}_wrist"); ims.append(r.render().copy()); r.close()
        print(arm, mt, "hover robot", k, sq, "ik err mm", round(e * 1000, 2), flush=True)
        del w
    iio.imwrite(out / f"hover_wrist_{arm}_old_vs_new.png", np.concatenate(ims, 1))

# ---- (2) occlusion ----
class OccHW(imaging.Occlusion):
    def __init__(self, world, cam, hw_only):
        super().__init__(world, cam)
        if hw_only:
            m = world.m
            self.arm_g = np.array([("wristhw" in (m.geom(i).name or "")) for i in range(m.ngeom)])


for arm in ("long",):
    rows = {}
    for hw in (False, True):
        w = world(arm, hw)
        cases = {"parked": None}
        for k, sq in ((0, "e2"), (1, "d7"), (1, "e4"), (0, "e4")):
            q5, e = hover_q(w, k, sq)
            if e < 0.004:
                cases[f"hover r{k} {sq}"] = (k, q5)
        for name, c in cases.items():
            w.reset_arms()
            if c:
                set_q(w, c[0], c[1])
            mujoco.mj_forward(w.m, w.d)
            for cam in ("overhead", "diag"):
                o = OccHW(w, cam, False)
                rows[(hw, name, cam, "all")] = o.measure()
                if hw:
                    o2 = OccHW(w, cam, True)
                    rows[(hw, name, cam, "housing only")] = o2.measure()
                    o2.r.close()
                o.r.close()
        del w
    for key, v in rows.items():
        hw, name, cam, what = key
        print("OCC", "housing_on" if hw else "housing_off", name, cam, what, "partly %.1f%% fully %.1f%%" % v, flush=True)
