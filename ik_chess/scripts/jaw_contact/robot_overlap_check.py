"""Do the two robots start inside each other? (#364 side finding) For every layout/arm combination: robot-robot contacts and deepest penetration right after build (step 0, before any mj_step),
after the scatter settle (SimWorld.__init__), and after reset_arms(); and, for the two-robot layout, how far the settled pieces differ from the same seed built with ONE robot."""
import sys, json
from pathlib import Path
import numpy as np, mujoco
ROOT = str(Path(__file__).resolve().parents[3]); sys.path.insert(0, ROOT + "/ik_chess")
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld

def rr(w):
    m, d = w.m, w.d
    isr = lambda g: m.body(int(m.geom_bodyid[g])).name.startswith(("r0_", "r1_"))
    rob = lambda g: m.body(int(m.geom_bodyid[g])).name[:2]
    n = 0; pen = 0.0
    for i in range(d.ncon):
        c = d.contact[i]; a, b = int(c.geom1), int(c.geom2)
        if isr(a) and isr(b) and rob(a) != rob(b):
            n += 1; pen = max(pen, -float(c.dist) * 1000)
    return n, round(pen, 1)

out = []
for arm in ("short", "long", "ext:140,150"):
    for two in (True, False):
        try:
            L = layout_for(0.057, "long" if arm != "short" else "short", two_robots=two, border=0.025, piece_set="polyhaven_staunton")
        except Exception as e:
            out.append(dict(arm=arm, two=two, error=str(e)[:80])); continue
        import ik_chess.world as W
        # step 0: build the model, forward only
        orig = mujoco.mj_step; cnt = [0]; step1 = {}
        def spy(m, d, *a, **k):
            orig(m, d, *a, **k); cnt[0] += 1
            if cnt[0] == 1: step1["rr"] = rr(type("X", (), dict(m=m, d=d))())
        mujoco.mj_step = spy
        try:
            w = SimWorld(L, seed=5, arm=arm, offset_frac=0.0, knight_tidy=True)
        finally:
            mujoco.mj_step = orig
        after_scatter = rr(w)
        w.reset_arms(); mujoco.mj_forward(w.m, w.d); after_reset = rr(w)
        for _ in range(50): mujoco.mj_step(w.m, w.d)
        after_reset50 = rr(w)
        out.append(dict(arm=arm, two_robots=two, nrobots=len(w.meta["robots"]), step1_robot_robot=step1.get("rr"), after_scatter=after_scatter, after_reset_arms=after_reset, after_reset_plus_50_steps=after_reset50))
        if two and arm == "long":
            two_pos = {n: np.array(w.pos(n)) for n in w.names}
            L1 = layout_for(0.057, "long", two_robots=False, border=0.025, piece_set="polyhaven_staunton")
            w1 = SimWorld(L1, seed=5, arm=arm, offset_frac=0.0, knight_tidy=True)
            names_ = [n for n in w.names if n in w1.names]; dd = [float(np.linalg.norm(two_pos[n][:2] - np.array(w1.pos(n))[:2]) * 1000) for n in names_]
            out[-1]["piece_xy_diff_vs_one_robot_mm"] = dict(max=round(max(dd), 2), median=round(float(np.median(dd)), 3), n_over_0p5mm=int(sum(x > 0.5 for x in dd)), n=len(dd), worst=[(names_[i], round(dd[i], 1), w.where.get(names_[i]), w1.where.get(names_[i])) for i in np.argsort(dd)[-3:]])
print("RO", json.dumps(out))
