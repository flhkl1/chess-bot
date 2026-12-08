import os
from pathlib import Path
from types import SimpleNamespace
import chess, numpy as np
from real import play as G
from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, PlanFailed, Session
from real.safety import EStop
from real.tests.test_place_top_545 import RIG, SETUP
from real.tests.test_preclose_settle_566 import WOODEN
from real.tests.test_play_sim import LINE, Engine
from real.tests.test_probe_castle import EV

def test_probe(tmp_path):
    bm = load_model(str(Path(__file__).parent / "data" / "board_model_rig42_ruler.json"))
    s = Session(Config(**RIG, setup={**SETUP, **WOODEN}), bm, DRY, out=lambda *a, **k: None, sleep=lambda x: None, estop=EStop(use_keyboard=False, use_signal=False))
    s.twin.mo.place_top_rel = True
    plans = []
    rm = s.robot_move
    def spy(board, mv, **kw):
        try:
            rep = rm(board, mv, **kw)
        except PlanFailed as e:
            plans.append((board.san(mv), False, str(e)[:100])); raise
        plans.append((board.san(mv), bool(rep.plan.ok), "" if rep.plan.ok else str(rep.plan.why)[:100]))
        return rep
    s.robot_move = spy
    human = [x for i, x in enumerate(LINE) if i % 2 == 0]; robot = [x for i, x in enumerate(LINE) if i % 2 == 1]
    typed = []
    for i, h in enumerate(human):
        typed.append(h)
        if i < len(robot): typed.append("")
    typed.append("q"); it = iter(typed)
    g = G.Game(s, chess.Board(), Engine(chess.Board(), robot), 0.0, None, lambda p: next(it), lambda *a: None, tmp_path / "log")
    try:
        g.run()
    except BaseException as e:      # noqa: BLE001
        print("GAME ENDED", type(e).__name__, str(e)[:120])
    log = list(getattr(s.twin.mo, "settle_log", []))
    secs = [x for _, x in log]
    pre = [x for w, x in log if w.startswith("before the slide")]; post = [x for w, x in log if w.startswith("after")]
    pk = [round(a + b, 3) for a, b in zip(pre, post)] if len(pre) == len(post) else None
    md = lambda v: float(np.median(v)) if v else 0.0
    print(f"RIGGAME tol={os.environ.get('IK_PRECLOSE_SETTLE_TOL','default')}: {len(log)} settles; per-settle median {md(secs):.3f} max {max(secs or [0]):.3f}; before-close median {md(pre):.3f} max {max(pre or [0]):.3f}; after-slide median {md(post):.3f} max {max(post or [0]):.3f}; per-pick sums {pk}; capped(>=0.99 s) {sum(1 for x in secs if x >= 0.99)}; plans {plans}")
    for e in EV[-14:]: print('GAME-EV', e)
