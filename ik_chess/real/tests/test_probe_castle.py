import os
from pathlib import Path
import chess, numpy as np
from ik_chess import motion as MO
from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session
from real.tests.test_place_top_545 import RIG, SETUP
from real.tests.test_preclose_settle_566 import WOODEN
from real.tests.test_play_sim import LINE

EV = []
def f(v): return [round(1000 * float(x), 2) for x in v]
_so = MO.Skills._settle
def _settle(self, why):
    w = self.w; n = self.focus
    p0 = np.array(w.pos(n)) if n else None; t0 = np.array(w.d.site_xpos[self.rb["site"]]); q0 = self.srv.q()[:5].copy()
    t = _so(self, why)
    p1 = np.array(w.pos(n)) if n else None; t1 = np.array(w.d.site_xpos[self.rb["site"]])
    EV.append(f"SETTLE {n} '{why}' {t:.2f}s: piece moved {f(p1 - p0) if n else None} mm (tilt {w.tilt_deg(n):.1f}), TCP moved {f(t1 - t0)} mm, joints moved max {1000*float(np.abs(self.srv.q()[:5]-q0).max()):.2f} mrad")
    return t
MO.Skills._settle = _settle
_co = MO.Skills._close
def _close(self, g_open, rate=1.2):
    w = self.w; n = self.focus
    gp = self.grasp_plan; yaw = float(gp["yaw"]); j = np.array([np.cos(yaw), np.sin(yaw)]); nn = np.array([-j[1], j[0]])
    tcp = np.array(w.d.site_xpos[self.rb["site"]]); pc = np.array(w.pos(n))
    d = pc[:2] - tcp[:2]
    EV.append(f"CLOSE {n}: piece centre minus TCP along closing axis {1000*float(d@j):.2f} mm, along pad {1000*float(d@nn):.2f} mm; TCP z above board {1000*(tcp[2]-w.L.board_top):.2f}, piece base z {1000*(pc[2]-w.L.board_top):.2f}; tilt {w.tilt_deg(n):.1f}; g_open {g_open:.3f} jaw q {float(self.srv.q()[5]):.3f}")
    return _co(self, g_open, rate)
MO.Skills._close = _close

def test_probe():
    tw = Session(Config(**RIG, setup={**SETUP, **WOODEN}), load_model(str(Path(__file__).parent / "data" / "board_model_rig42_ruler.json")), DRY, out=lambda *x, **k: None).twin
    tw.mo.place_top_rel = True
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    b = chess.Board()
    for san in LINE[:15]:
        b.push_san(san)
    mv = b.parse_san("O-O")
    p = tw.plan_move(b, mv, np.asarray(lh.traj[-1], float), None)
    print(f"CASTLE tol={os.environ.get('IK_PRECLOSE_SETTLE_TOL','default')}: ok={p.ok} why={p.why!r}")
    for e in EV: print("CASTLE-EV", e)
