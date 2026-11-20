"""Steady-hold pad normal force per piece type: after the jaws stall on the piece (+0.3 s) the sum of the contact normal forces between the piece and the fixed pad / the moving jaw,
the gripper actuator torque, and what the close did to the piece (displacement, tilt). One move per type from a sparse FEN, oracle off.
python hold_force.py SEED   (IK_HOLD_SQUEEZE, IK_JAW_MU, IK_CLOSE_RATE from the environment)"""
import os, sys, json
from pathlib import Path
import chess, mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.pieces import radius_at
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
seed = int(sys.argv[1])
CASES = [("pawn", "4k3/8/8/8/8/8/4P3/4K3 w - - 0 1", "e2e4", "w_P_4"), ("knight", "4k3/8/8/8/8/8/8/1N2K3 w - - 0 1", "b1c3", None), ("bishop", "4k3/8/8/8/8/8/8/2B1K3 w - - 0 1", "c1f4", None),
         ("rook", "4k3/8/8/8/8/8/8/R3K3 w - - 0 1", "a1a4", None), ("queen", "4k3/8/8/8/8/8/8/3QK3 w - - 0 1", "d1d4", None), ("king", "4k3/8/8/8/8/8/8/4K3 w - - 0 1", "e1e2", None)]
for typ, fen, mv, _ in CASES:
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.1, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k, log=(print if os.environ.get("IK_VERBOSE") else None)) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
    pl.adjust = False
    b = chess.Board(fen)
    pl.reset(b)
    rec = {}
    orig = Skills._close

    def _cl(self, g_open, *a, _typ=typ, **k):
        name = self.focus
        p0 = w.pos(name).copy()
        out = orig(self, g_open, *a, **k)
        if out is None:
            return out
        self.srv.wait(0.3)
        gs = set(int(g) for g in self.cl.piece_g[name])
        f6 = np.zeros(6)
        n_fixed = n_mov = 0.0
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in gs) != (g2 in gs):
                o = g2 if g1 in gs else g1
                bn = w.m.body(w.m.geom_bodyid[o]).name
                if "gripper" not in bn and "moving_jaw" not in bn:
                    continue
                mujoco.mj_contactForce(w.m, w.d, i, f6)
                if "moving_jaw" in bn:
                    n_mov += abs(float(f6[0]))
                else:
                    n_fixed += abs(float(f6[0]))
        ga = w.meta["robots"][self.k]["qadr"][5]
        act = float(self.srv.d.actuator_force[self.rb["act"][5]]) if hasattr(self.srv.d, "actuator_force") else float("nan")
        geo = []
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in gs) != (g2 in gs):
                o = g2 if g1 in gs else g1
                bn = w.m.body(w.m.geom_bodyid[o]).name
                if "gripper" not in bn and "moving_jaw" not in bn:
                    continue
                nrm = np.array(c.frame[:3])
                geo.append(("mov" if "moving_jaw" in bn else "fix", round(float(np.degrees(np.arcsin(min(1.0, abs(nrm[2]))))), 1), round(float(c.pos[2] - w.L.board_top) * 1000, 1)))
        sp = self.spec(name)
        rec.update(contacts=len(geo), contact_normal_tilt_deg_and_height_mm=geo[:8], gh_mm=round(sp[1] * 1000, 1), radius_slope=round(float((radius_at(sp[0], sp[1] + 0.002, w.L.piece_scale, w.L.piece_set) - radius_at(sp[0], sp[1] - 0.002, w.L.piece_scale, w.L.piece_set)) / 0.004), 2))
        rec.update(piece=name, n_fixed=round(n_fixed, 2), n_moving=round(n_mov, 2), act_torque_Nm=round(act, 3), gap_mm=round(self.gap_of(float(self.srv.q()[5])) * 1000, 1),
                   disp_mm=round(float(np.linalg.norm(w.pos(name)[:2] - p0[:2])) * 1000, 1), tilt=round(float(w.tilt_deg(name)), 1))
        return out
    Skills._close = _cl
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(mv))
    Skills._close = orig
    rec.update(typ=typ, seed=seed, ok=r.ok, why=r.why, err_mm=round(float(r.err_mm), 1), squeeze=os.environ.get("IK_HOLD_SQUEEZE", "0.05"), mu=os.environ.get("IK_JAW_MU", "0.3(default)"),
               touches={k: v for k, v in r.touches.items() if v > 0}, place_log=[dict(p_) for m_ in mos for p_ in m_.place_log], gh_neck=os.environ.get("IK_GH_NECK", "0"), sha=os.environ.get("IK_SHA", "?"))
    print("FORCE", json.dumps(rec), flush=True)
    del pl, mos, w
    import gc; gc.collect()
