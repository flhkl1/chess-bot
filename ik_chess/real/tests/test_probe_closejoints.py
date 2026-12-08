import os
from pathlib import Path
import chess, numpy as np, pytest
from ik_chess import motion as MO
from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session
from real.tests.test_place_top_545 import RIG, SETUP
from real.tests.test_preclose_settle_566 import WOODEN

CASES = {"pawn": ("p", "e7", "e5"), "knight": ("n", "b8", "c6"), "bishop": ("b", "c8", "d7"), "rook": ("r", "a8", "a7"), "queen": ("q", "d8", "d7"), "king": ("k", "e8", "e7")}

@pytest.mark.parametrize("settle", [False, True])
@pytest.mark.parametrize("typ", list(CASES))
def test_probe(typ, settle, monkeypatch):
    MO.PRECLOSE_SETTLE = settle
    sym, a, b = CASES[typ]
    tw = Session(Config(**RIG, setup={**SETUP, **WOODEN}), load_model(str(Path(__file__).parent / "data" / "board_model_rig42_ruler.json")), DRY, out=lambda *x, **k: None).twin
    tw.mo.place_top_rel = True
    rec = []
    orig = MO.Skills._close
    def spy(self, g_open, rate=1.2):
        srv = self.srv
        gp = getattr(self, "grasp_plan", None)
        rec.append(dict(dq=np.degrees(srv.q()[:5] - srv.q_cmd[:5]), tcp_z=1000 * (float(srv.d.site_xpos[self.rb["site"]][2]) - self.w.L.board_top), t=srv.t))
        return orig(self, g_open, rate)
    monkeypatch.setattr(MO.Skills, "_close", spy)
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    bd = chess.Board(None); bd.set_piece_at(chess.parse_square(a), chess.Piece.from_symbol(sym)); bd.turn = chess.BLACK
    p = tw.plan_move(bd, chess.Move.from_uci(a + b), np.asarray(lh.traj[-1], float), None)
    gp = tw.mo.grasp_plan if hasattr(tw.mo, "grasp_plan") else None
    plan_z = None if gp is None else round(1000 * (float(tw.mo.kin.fk(gp["qs"][-1])[0][2]) - tw.w.L.board_top), 2)
    r = rec[0] if rec else None
    print(f"CLOSE {typ} settle={settle}: ok={p.ok} why={p.why!r}; planned TCP z above board {plan_z} mm; "
          + ("no close recorded" if r is None else f"at the close TCP z {r['tcp_z']:.2f} mm; q-q_cmd deg (pan, shoulder, elbow, wrist_flex, roll) {np.round(r['dq'], 3).tolist()}") + f"; settles {getattr(tw.mo, 'settle_log', None)}")
