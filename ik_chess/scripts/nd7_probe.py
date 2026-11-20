"""g016 ply 16 (Nb8-d7) from the exact ply-15 checkpoint (tests/fixtures/g016_ply15_ck.pkl): one attempt with the grasp aim shifted by MM at ANGLE degrees.
python nd7_probe.py MM ANGLE_DEG REFINE(0/1)   -> prints ok/phase/why and the knight's true centre vs the aim"""
import os, pickle, sys
from pathlib import Path
import chess
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
mm, ang, refine = float(sys.argv[1]), np.radians(float(sys.argv[2])), sys.argv[3] == "1"
yaw_off = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=116, arm="long", offset_frac=0.1, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k, log=print) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=116) if refine else None)
pl.adjust = True
b = chess.Board("rnbqk2r/ppp1bp1p/4p3/5p2/3P4/5NN1/PPP2PPP/R2QKB1R b KQkq - 1 8")
pl.reset(b)
pl.restore(pickle.load(open(Path(__file__).resolve().parents[1] / "tests" / "fixtures" / "g016_ply15_ck.pkl", "rb")))
if yaw_off:          # rotate the knight about its vertical axis AFTER the checkpoint restore (a knight facing outside the +-23 deg prior)
    import mujoco as _mj
    a0 = w.qadr["b_N_0"]; th = np.radians(yaw_off); qq = np.zeros(4)
    _mj.mju_mulQuat(qq, np.array([np.cos(th / 2), 0, 0, np.sin(th / 2)]), w.d.qpos[a0 + 3:a0 + 7].copy())
    w.d.qpos[a0 + 3:a0 + 7] = qq; _mj.mj_forward(w.m, w.d)
off = mm / 1000 * np.array([np.cos(ang), np.sin(ang)])
orig = Skills.pick
Skills.pick = lambda self, name, c_xy, *a, **k: orig(self, name, np.asarray(c_xy, float)[:2] + off, *a, **k)
print("knight true xy", np.round(w.pos("b_N_0")[:2], 4), "aim offset mm", mm, "deg", np.degrees(ang), "refine", refine)
import os, mujoco
FR = os.environ.get("PROBE_FRAMES")
if FR:
    os.makedirs(FR, exist_ok=True)
    rd = mujoco.Renderer(w.m, 540, 720)
    cams = []
    for az in (20, 110):
        c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE; c.distance = 0.20; c.azimuth = az; c.elevation = -25
        cams.append(c)
    cnt = [0, 0]
    k0 = 0 if True else 1
    def hook(srv, _w=w):
        cnt[0] += 1
        kp = _w.pos("b_N_0")
        tcp = mos[0].srv.d.site_xpos[mos[0].rb["site"]]
        if cnt[0] % 5 == 0 and np.linalg.norm(tcp[:2] - kp[:2]) < 0.05 and tcp[2] < 0.09 and cnt[1] < 60:
            for i, c in enumerate(cams):
                c.lookat[:] = [kp[0], kp[1], 0.04]
                rd.update_scene(_w.d, camera=c)
                import imageio.v2 as iio
                iio.imwrite(f"{FR}/f{cnt[1]:03d}_{i}.png", rd.render())
            cnt[1] += 1
    w.clock.hooks.append(hook)
_oc = Skills._close
def _cl(self, g_open, *a, **k):
    out = _oc(self, g_open, *a, **k)
    if self.k != 0:
        return out
    gs = set(int(g) for g in self.cl.piece_g["b_N_0"])
    cs = []
    for i in range(w.d.ncon):
        c = w.d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
        if g1 in gs or g2 in gs:
            o = g2 if g1 in gs else g1
            if o in gs: continue
            cs.append((w.m.body(w.m.geom_bodyid[o]).name[-18:], w.m.geom(o).name or o, round(float(c.pos[2] - w.L.board_top) * 1000, 1), round(float(c.dist) * 1000, 2)))
    print("AFTER CLOSE knight", np.round(w.pos("b_N_0") * 1000, 1), "tilt", round(float(w.tilt_deg("b_N_0")), 1), "gripper q", round(float(self.srv.q()[5]), 3), "tcp", np.round(self.srv.d.site_xpos[self.rb["site"]] * 1000, 1), "contacts", cs)
    return out
Skills._close = _cl
pl.touch, pl.handled = {}, set()
r = pl.play(b, chess.Move.from_uci("b8d7"))
print("RESULT", "sha", os.environ.get("IK_SHA", "?"), "mm", mm, "deg", np.degrees(ang), "refine", refine, "ok", r.ok, r.phase, r.why, "err", round(float(r.err_mm), 1), "touches", dict(r.touches), "drag", dict(r.drag), "nontarget_disp", round(float(r.nontarget_max_disp_mm), 2))
print("FINAL knight pos mm", np.round(w.pos("b_N_0") * 1000, 1), "tilt", round(float(w.tilt_deg("b_N_0")), 1), "where", w.where.get("b_N_0"))
print("held rel (jaw frame)", None if mos[0].rel is None else np.round(mos[0].rel[:3, 3] * 1000, 1))
print("PLACE_LOG", [x for m in mos for x in m.place_log][-2:])
