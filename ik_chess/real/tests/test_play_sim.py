"""A whole game through play.py's path on the twin of the team's rig (stock arm, measured wrist housing, dry run), with a
castle (nov21-old learnings 20 and 22: the housing must not meet the arm on rank 8, wrist roll stays under its ceiling,
an aborted move is finished by hand before the board is read again).

The human's moves come from a script (typed at the prompt), the robot's from a scripted 'engine'; the Session is the real
one in dry mode, so every robot move is PLANNED by the twin; each plan is checked for the invariants below."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import json
from types import SimpleNamespace

import chess
import numpy as np
import pytest

from real import play as G
from real.config import Config
from real.session import DRY, PlanFailed, Session
from real.safety import EStop
from real.tests.test_boardlayout import make_model
from real.tests.test_twin import HOUSING, REST_DEG, T_GRIPPER_CAM

# 1.e4 e5 2.Nf3 Nc6 3.Bb5 a6 4.Ba4 Nf6 5.O-O Be7 6.Re1 b5 7.Bb3 d6 8.c3 O-O   (Ruy Lopez: the robot is Black, castles on move 8)
LINE = "e4 e5 Nf3 Nc6 Bb5 a6 Ba4 Nf6 O-O Be7 Re1 b5 Bb3 d6 c3 O-O".split()
ROLL_MAX_DEG = 57.0


class Engine:
    def __init__(self, board, robot_sans):
        self.todo = list(robot_sans)
        self.board = board

    def play(self, board, limit):
        return SimpleNamespace(move=board.parse_san(self.todo.pop(0)))


@pytest.fixture(scope="module")
def game_run(tmp_path_factory):
    d = tmp_path_factory.mktemp("rig")
    he = d / "wrist_hand_eye.json"
    he.write_text(json.dumps({"T_gripper_cam": T_GRIPPER_CAM}))
    cfg = Config(arm="stock", hand_eye=str(he), home_q_deg=REST_DEG, wrist_roll_max_deg=ROLL_MAX_DEG, clock=False,
                 setup={"wrist_housing": HOUSING, "arm_raise": 0.0431, "tray_sides": [-1], "tray_cols": 3, "tray_rows": 4,
                        "human_keeps_captures": True})
    bm = make_model("black", cx=-12.2, cy=250.8, yaw_files=180.0, z=13.5)
    s = Session(cfg, bm, DRY, out=lambda *a: None, sleep=lambda s: None, estop=EStop(use_keyboard=False, use_signal=False))
    plans = []
    robot_move = s.robot_move

    def spy(board, mv, **kw):
        try:
            rep = robot_move(board, mv, **kw)
        except PlanFailed as e:                        # a failed plan is a recorded failure with its reason, not a missing entry (#206)
            plans.append((board.san(mv), SimpleNamespace(ok=False, why=str(e), failed=True)))
            raise
        plans.append((board.san(mv), rep.plan))
        return rep
    s.robot_move = spy
    human = [san for i, san in enumerate(LINE) if i % 2 == 0]
    robot = [san for i, san in enumerate(LINE) if i % 2 == 1]
    typed = []
    for i, h in enumerate(human):                      # prompts in order: one per human move, plus one "press Enter" per robot move
        typed.append(h)
        if i < len(robot):
            typed.append("")                           # "Please make my move ... by hand" (a dry run: the arm did not move)
    typed.append("q")
    it = iter(typed)
    g = G.Game(s, chess.Board(), Engine(chess.Board(), robot), 0.0, None, lambda p: next(it), lambda *a: None, d / "log")
    with pytest.raises(G.Stop):                        # the script ends with q after the 8th robot move's turn is over
        g.run()
    return s, g, plans


def test_the_whole_line_is_played_and_every_robot_move_is_planned(game_run):
    s, g, plans = game_run
    assert all(p.ok for _, p in plans), [(n, p.why) for n, p in plans if not p.ok]
    assert [san for san, _ in plans] == [san for i, san in enumerate(LINE) if i % 2 == 1]
    assert [m.uci() for m in g.board.move_stack][:len(LINE)] == [chess.Board().parse_san(LINE[0]).uci()] + [m.uci() for m in g.board.move_stack][1:len(LINE)]
    assert len(g.board.move_stack) == len(LINE)


def test_the_castle_is_planned_with_king_and_rook(game_run):
    _, _, plans = game_run
    p = dict(plans)["O-O"]
    assert p.ok and len(p.traj) > 200 and len(p.checkpoints) >= 2          # a king grasp and a rook grasp


def test_wrist_roll_stays_under_the_ceiling_on_every_move(game_run):
    _, _, plans = game_run
    for n, p in plans:
        assert np.asarray(p.traj)[:, 4].max() <= np.radians(ROLL_MAX_DEG) + 1e-6, n


def test_the_housing_never_meets_the_arm(game_run):
    s, _, plans = game_run
    cl = s.twin.mo.cl
    assert cl.mount_g
    for n, p in plans:
        d = min(cl.self_dist(q) for q in np.asarray(p.traj)[::6])
        assert d > 0.0, (n, d)                                             # d includes the 5 mm self margin


def test_the_game_state_is_saved(game_run):
    _, g, _ = game_run
    assert (g.log_dir / "game.pgn").exists() and (g.log_dir / "game.fen").read_text().strip() == g.board.fen()
