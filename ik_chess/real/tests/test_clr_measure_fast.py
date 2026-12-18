"""The pruned `clr_measure.measure` must return EXACTLY what the original (`measure_reference`) returns, on real planned moves: a castle, a grasp-limited move and a capture, plan.ok both ways.
(Speed: the original called mj_geomDistance for every arm geom x piece geom on every tick, about 140 s per measurement; pairs whose bounding spheres are > CAP + 5 mm apart cannot be closer
than CAP, so the pruned version skips them and calls the rest in the original order.) choose_not_worse reads only the dict, so equal dicts mean the same plan is chosen."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import time
from pathlib import Path

import chess
import pytest

ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")
CASES = [("Nf3 g6 d4 Bg7 c4 Nf6 Nc3 O-O", "O-O"), ("e4 e5 Nf3 Nc6 Bb5 a6", "a6"), ("e4 d5 exd5 Qxd5", "Qxd5")]


@pytest.fixture(scope="module", autouse=True)
def _dec10_settings():
    """From the Dec 10 rig branch: this checks the rig's own twin, which plans with the launcher's settings (real/dec10_settings.py). Main's servo-lag
    model (#478) never ran on the arm; with it these moves miss (#615). User 2026-12-14: "fix everything"."""
    from real.dec10_settings import dec10_env
    with dec10_env():
        yield


@pytest.fixture(scope="module")
def session():
    from real.boardlayout import load_model
    from real.config import Config
    from real.session import DRY, Session
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    return Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)


@pytest.mark.parametrize("line,san", CASES)
def test_pruned_measure_equals_the_reference(session, line, san):
    from real.clr_measure import measure, measure_reference
    b = chess.Board()
    for t in line.split():
        mv = b.parse_san(t)
        if t == san and b.turn == chess.BLACK:
            break
        b.push(mv)
    mv = b.parse_san(san)
    plan = session.twin.plan_move(b, mv, session._sim_q.copy(), None)
    assert plan.ok, plan.why
    t0 = time.time(); ref, rrows = measure_reference(session.twin, plan, b, mv); t_ref = time.time() - t0
    t0 = time.time(); fast, frows = measure(session.twin, plan, b, mv); t_fast = time.time() - t0
    print(f"MEASURE {san}: reference {t_ref:.1f} s, pruned {t_fast:.1f} s ({t_ref / max(t_fast, 1e-9):.1f}x), {ref['ticks']} ticks")
    assert fast == ref
    assert frows == rrows
