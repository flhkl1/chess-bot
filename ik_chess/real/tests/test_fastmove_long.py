"""The fast mover on the long rig's own config (calib/ik_real_long.json: the 42 mm board and the wooden set, its queen 81 mm and king 73 mm
measured in #558). The hover and the carry come from that set, and a queen carried over a standing king keeps its base above the king: 12-07
19:26, a fast d6 -> d8 carried the queen over the king on d7 with the plastic set's constants (tallest 55 mm), its base at ~67 mm, and the king
went missing from the overhead read. Builds the real twin (MuJoCo)."""
import os
from pathlib import Path

import chess
import numpy as np
import pytest

from real import fastmove as FM

ROOT = Path(__file__).resolve().parents[3]
CFG = ROOT / "calib" / "ik_real_long.json"
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "piece_profiles_long.json").exists(), reason="needs the long rig's wooden-set profiles")


@pytest.fixture(scope="module")
def long_twin():
    from real.boardlayout import load_model
    from real.config import Config
    from real.twin import Twin
    cwd = os.getcwd()
    os.chdir(ROOT)                                  # the rig's config names its files relative to the repo root
    try:
        cfg = Config.load(str(CFG))
        tw = Twin(cfg, load_model(cfg.board_model))
    finally:
        os.chdir(cwd)
    FM.set_speeds(cfg)
    yield cfg, tw
    FM.set_speeds(None)


@pytest.fixture(autouse=True)
def _no_budget(monkeypatch):
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 120.0)       # a cold grasp-IK memo on a shared runner: the rig's 2.5 s search budget is not tested here


def _rest(tw):
    q = np.asarray(tw.ready_q(), float).copy()
    q[4] = 0.0                                             # FastHands' rest pose
    return q


def _plan(cfg, tw, fen, uci):
    try:
        return FM.plan(tw, chess.Board(fen), chess.Move.from_uci(uci), _rest(tw), cfg, q_end=_rest(tw), cap_s=None)
    except FM.FastPlanError as e:
        pytest.fail(f"no fast plan for {uci} at the wooden set's heights (hover {1000 * FM.hover_z(tw):.0f} mm): {str(e)[:1500]}")


def _held_base(tw, p, name):
    """The held piece's base (n, 3) from the grasp checkpoint to the release: gh under the TCP along the approach axis."""
    c = p.checkpoints[0][0]
    g = p.traj[:, 5]
    rel = next(k for k in range(c + 1, len(p.traj)) if g[k] > g[k - 1] + 1e-4)          # the jaw begins to open
    gh = float(tw.mo.spec(name)[1])
    out = []
    for q in p.traj[c:rel]:
        tcp = np.asarray(tw.kin.fk(q[:5])[0], float)
        tilt, _ = tw.kin.tilt_yaw_deg(q[:5])
        out.append(tcp + gh * FM._axis(tw, tcp[:2], tilt))
    return np.array(out)


def test_the_hover_and_the_carry_heights_come_from_the_wooden_set(long_twin):
    cfg, tw = long_twin
    assert tw.L.tallest == pytest.approx(0.081, abs=1e-6)
    assert FM.tallest_m(tw) == pytest.approx(0.081, abs=1e-6)
    assert FM.hover_z(tw) == pytest.approx(0.081 + FM.HOVER_CLEAR, abs=1e-6)


@pytest.mark.parametrize("fen,uci,over,must_plan", [         # not chess moves: pick-and-places over a piece, as the rig's rig_pnp.py makes them
    ("4k3/8/8/8/8/3K4/3Q4/8 w - - 0 1", "d2d4", "d3", True),       # mid-board, the white queen over the white king
    ("8/3k4/3q4/8/8/8/8/4K3 b - - 0 1", "d6d8", "d7", False),      # the 19:26 move, next to the base: lifting the queen's base over the king
])                                                                  # is out of the long arm's reach there; refused, never planned through it
def test_a_queen_carried_over_a_standing_king_keeps_its_base_above_the_king(long_twin, fen, uci, over, must_plan):
    cfg, tw = long_twin
    try:
        p = FM.plan(tw, chess.Board(fen), chess.Move.from_uci(uci), _rest(tw), cfg, q_end=_rest(tw), cap_s=None)
    except FM.FastPlanError as e:
        if must_plan:
            pytest.fail(f"no fast plan for {uci} (hover {1000 * FM.hover_z(tw):.0f} mm): {str(e)[:1500]}")
        return                                                      # refused: the move is made by hand
    queen, king = tw.player.sq2name[uci[:2]], tw.player.sq2name[over]
    base = _held_base(tw, p, queen)
    k_xy = np.asarray(tw.L.square_xy(over), float)
    king_top = float(tw.L.top_at(k_xy)) + float(tw.mo.spec(king)[3])
    assert float(tw.mo.spec(king)[3]) == pytest.approx(0.073, abs=1e-6)
    near = np.linalg.norm(base[:, :2] - k_xy, axis=1) < 0.030                # the queen's foot (r 12 mm) over the king's (r 12 mm), 6 mm to spare
    assert near.any(), f"the carry does not pass over {over}"
    gap = float(base[near, 2].min()) - king_top
    assert gap > 0.006, f"the queen's base passes {1000 * gap:.1f} mm over the king's top (CARRY_CLEAR {1000 * FM.CARRY_CLEAR:.0f} mm)"


def test_a_queen_carried_over_a_pawn_carries_low_and_clears_it(long_twin):
    """The low carry (#578 b): over a standing pawn the queen's base rides CARRY_CLEAR over the pawn, not over the set's tallest piece (the king, 73 mm / the queen, 81),
    and the carried queen and the arm stay clear of the pawn at every tick."""
    cfg, tw = long_twin
    fen, uci = "4k3/8/8/8/8/3P4/3Q4/4K3 w - - 0 1", "d2d4"
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    p = FM.plan(tw, board, mv, _rest(tw), cfg, q_end=_rest(tw), cap_s=None)
    ign = _moved_bodies(tw, board, mv)
    hd, hk, hwho = _carried_gap(tw, p, ign[0], ign[1:], seen=True)
    d = min(tw.mo.cl.min_dist(q, ignore=ign, floor=False, statics=False) for q in p.traj)
    assert hd >= FM.MIN_CLEAR and d >= FM.MIN_CLEAR, f"the carried queen is {1000 * hd:.2f} mm, the arm {1000 * d:.2f} mm from a standing piece"
    base = _held_base(tw, p, ign[0])
    assert float(base[:, 2].max()) - float(tw.L.top_max) < FM.tallest_m(tw) + FM.CARRY_CLEAR - 0.01, "the carry is as high as over the set's tallest piece"


def test_a_carry_to_the_tray_stays_level_over_the_board(long_twin):
    """A capture's victim rides to the robot's tray on the table, ~25 mm under the board top: its carry stays at the board's height
    until it is over the tray (it used to slope down towards the table across the board's edge)."""
    cfg, tw = long_twin
    p = _plan(cfg, tw, "4k3/8/8/8/3Q4/4q3/8/7K b - - 0 1", "e3d4")      # the white queen on d4 goes to the tray first
    victim = tw.player.sq2name["d4"]
    base = _held_base(tw, p, victim)
    top = float(tw.L.top_max)
    on_board = np.array([tw.L.square_of_xy(b[:2]) is not None for b in base])
    high = base[:, 2] > top + FM.tallest_m(tw)
    assert on_board.any() and high.any()
    i0 = int(np.argmax(high))                                               # up at the carry height over d4
    off = np.flatnonzero(~on_board[i0:])
    i1 = i0 + (int(off[0]) if len(off) else len(base))                      # off the squares, towards the tray
    assert i1 > i0 and high[i0:i1].all(), (f"the carried queen dips to {1000 * (base[i0:i1, 2].min() - top):.0f} mm over the board top before it "
                                           f"leaves the squares (the tallest piece: {1000 * FM.tallest_m(tw):.0f} mm)")


# Next to the long arm's base (rank 8) some moves had no fast plan. CI 47981195996 (hovers 75 / 85 / 95 / 103 mm, tallest 55 / 73 / 81 mm):
#   the king and the queen on e8 / d8 had none at ANY of those heights: the lift out of the column had no IK even toward the old carry
#   (tallest 55 mm), with #558's grips 35-53 mm up those pieces. #578's grasp poses (the pick search backtracks over them, lift-first poses
#   from calib/fastmove_poses_long.json) fix that: d8f6 and e8g8 plan now (every tick is checked in test_fastmove_moved_581.py and below);
#   f8c5 plans while the carry clears 73 mm (the king) but not 81 mm (the queen, the set's tallest), the bishop's base then ~93 mm up.
NO_CARRY = pytest.mark.xfail(strict=True, reason="#542: next to the base the bishop cannot be carried over the set's tallest piece (the 81 mm "
                                                 "queen; it can over the 73 mm king): refused, made by hand")
OPEN_W = "r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQK2R w KQkq - 4 4"      # Italian: both sides may castle short
OPEN_B = "r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/3P1N2/PPP2PPP/RNBQ1RK1 b kq - 0 5"


@pytest.mark.parametrize("fen,uci", [
    (chess.STARTING_FEN, "e2e4"),
    (chess.STARTING_FEN, "g1f3"),
    ("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "d7d5"),
    ("rnbqkbnr/pppppppp/8/8/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 1", "b8c6"),
    ("rnbqkbnr/pppppppp/8/8/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 1", "g8f6"),
    ("rnbqk2r/pppp1ppp/5n2/2b1p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 3 3", "h8f8"),
    ("rnbqkbnr/ppp2ppp/3p4/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R w KQkq - 0 3", "d1e2"),
    (OPEN_W, "e1g1"),
    ("rnbqkbnr/ppp2ppp/3p4/4p3/4P3/5N2/PPPPQPPP/RNB1KB1R b KQkq - 1 3", "d8f6"),
    (OPEN_B, "e8g8"),
    ("rnbqkbnr/pppp1ppp/8/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 2", "f8c5"),
])
def test_moves_on_both_ranks_still_plan_at_the_wooden_set_heights(long_twin, monkeypatch, fen, uci):
    """The raised hover (103 mm) and carries (the held piece's base 93 mm up) must still reach the back ranks: rank 8 next to the base, rank 1 at
    full reach (castling included, e8g8 next to the base too since #578). A move marked NO_CARRY would not plan (none is marked now)."""
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 400.0)        # d8f6 (#578): ~20 s of search on a cold memo, more on a shared runner
    cfg, tw = long_twin
    p = _plan(cfg, tw, fen, uci)
    assert len(p.kinds) == len(p.traj) and p.checkpoints


# ---- #579: every tick of a plan that plans, scanned against the standing pieces --------------------------------------------------------------
# fastmove._clear checks a few ticks and skips the ones in between by how far the arm can travel in the room the last reading showed. The
# reading is capped at the floor's 50 mm when no piece is in the arm geoms' 20 mm contact margin, so a skip could run over a piece standing
# 21-50 mm away. 12-08: d1e2 (the jaw 3.6 mm into the white king over 5 ticks of the carry), found by this scan.
SCAN_CASES = [
    (chess.STARTING_FEN, "e2e4"),
    (chess.STARTING_FEN, "g1f3"),
    ("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "d7d5"),
    ("rnbqkbnr/pppppppp/8/8/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 1", "b8c6"),
    ("rnbqkbnr/pppppppp/8/8/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 1", "g8f6"),
    ("rnbqk2r/pppp1ppp/5n2/2b1p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 3 3", "h8f8"),
    ("rnbqkbnr/ppp2ppp/3p4/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R w KQkq - 0 3", "d1e2"),
    ("4k3/8/8/8/3Q4/4q3/8/7K b - - 0 1", "e3d4"),
]


def _moved_bodies(tw, board, mv):
    """The bodies a plan of `mv` carries (the planner ignores them in its clearance checks): the mover, and the captured piece."""
    sq2 = tw.player.sq2name
    names = [sq2[chess.square_name(mv.from_square)]]
    if board.is_capture(mv):
        vsq = mv.to_square if not board.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
        names.append(sq2[chess.square_name(vsq)])
    return tuple(names)


def _carried_gap(tw, p, name, ign, seen=False):
    """The carried piece (in the jaw as the executor holds it: its centre one grip radius from the TCP, against the fixed pad) against the
    standing ones, tick by tick over the mover's carry ticks (lift, carry, down, release): (smallest gap m, tick, who). A gap below 0 is an overlap (without
    `seen` the piece geoms carry no contact margin: a near miss reads 1.0)."""
    import mujoco
    cl = tw.mo.cl
    c = p.checkpoints[-1][0]                          # the mover's grasp (a capture takes the victim to the tray first)
    gb = cl.rb["gbody"]
    for a, v in zip(cl.rb["qadr"], p.traj[c]):
        cl.pd.qpos[a] = v
    mujoco.mj_kinematics(cl.pm, cl.pd)
    T, Tp = np.eye(4), np.eye(4)
    T[:3, :3], T[:3, 3] = cl.pd.xmat[gb].reshape(3, 3), cl.pd.xpos[gb]
    Tp[:3, :3], Tp[:3, 3] = tw.w.mat(name), tw.w.pos(name)
    tcp = np.asarray(tw.kin.fk(p.traj[c][:5])[0], float)
    yaw = np.radians(tw.kin.tilt_yaw_deg(p.traj[c][:5])[1])
    Tp[:2, 3] = tcp[:2] - float(tw.mo.spec(name)[2]) * np.array([np.cos(yaw), np.sin(yaw)])      # pressed against the fixed pad, as the executor believes it holds the piece (motion.py)
    rel = np.linalg.inv(T) @ Tp
    worst = (1.0, None, None)
    for k in (k for k in range(c, len(p.traj)) if p.kinds[k] == "carry"):       # the ticks the planner checks the piece on
        _, who = tw.mo.cl.min_dist(p.traj[k], held=name, rel=rel, ignore=(name,) + tuple(ign), statics=False, detail=True, **({"held_seen": True} if seen else {}))
        if cl.held_best < worst[0]:
            worst = (cl.held_best, k, who)
    return worst


def test_d1e2_carries_the_queen_the_planners_bound_clear_of_every_standing_piece(long_twin):
    """With the contact margin on the carried piece (held_seen) a near miss shows as a positive gap: the planner's MIN_CLEAR holds for the piece too."""
    cfg, tw = long_twin
    fen, uci = SCAN_CASES[6]
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    p = _plan(cfg, tw, fen, uci)
    ign = _moved_bodies(tw, board, mv)
    margins = tw.mo.cl.pm.geom_margin.copy()
    hd, hk, hwho = _carried_gap(tw, p, ign[0], ign[1:], seen=True)
    assert np.array_equal(tw.mo.cl.pm.geom_margin, margins), "the margin on the carried piece must not outlive the reading"
    assert hd >= FM.MIN_CLEAR, f"{uci}: the carried {ign[0]} is {1000 * hd:.2f} mm from {hwho[2] + ' / ' + hwho[3] if hwho else '?'} at tick {hk}"


def test_a_carry_in_which_the_held_piece_overlaps_a_standing_piece_is_not_planned(long_twin, monkeypatch):
    """#579: the carried piece rides in the jaw and a standing piece beside the path can overlap it. A twin clearance that reports such an overlap
    whenever it is asked about the held piece must make every carry fail: the planner has to ask (held= / rel=) on the carry ticks, not only
    about the arm. (e2e4; the clearance of everything else is the real one.)"""
    cfg, tw = long_twin
    cl = tw.mo.cl
    real = cl.min_dist

    def overlap_when_held(q6, held=None, rel=None, **kw):
        if held is not None:
            return (-0.005, ("g1", "g2", "w_P_3", "b_P_3")) if kw.get("detail") else -0.005
        return real(q6, **kw)

    monkeypatch.setattr(cl, "min_dist", overlap_when_held)
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 20.0)
    with pytest.raises(FM.FastPlanError):
        FM.plan(tw, chess.Board(), chess.Move.from_uci("e2e4"), _rest(tw), cfg, q_end=_rest(tw), cap_s=None)
    assert any("-5.0 mm" in w for w in FM.WHY), f"refused for another reason: {FM.WHY[-3:]}"


NEAR_BASE = [
    ("rnbqkbnr/ppp2ppp/3p4/4p3/4P3/5N2/PPPPQPPP/RNB1KB1R b KQkq - 1 3", "d8f6"),
    ("rnbqkbnr/pppp1ppp/8/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 2", "f8c5"),
]


@pytest.mark.parametrize("fen,uci", NEAR_BASE)
def test_the_rank_8_moves_next_to_the_base_plan_and_stay_clear_within_15_deg(long_twin, monkeypatch, fen, uci):
    """#578: the queen and the bishop next to the long arm's base plan once the search backtracks over the grasp poses (the first pose that
    grasps cannot always lift). Every tick keeps the arm and the carried piece clear of the standing pieces, and the jaw stays within 15 deg
    (0.05 deg of IK rounding) on every tick but the transit."""
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 400.0)        # d8f6 takes ~20 s of search on a cold memo; the rig's 2.5 s budget is not tested here
    cfg, tw = long_twin
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    p = _plan(cfg, tw, fen, uci)
    ign = _moved_bodies(tw, board, mv)
    d = min(tw.mo.cl.min_dist(q, ignore=ign, floor=False, statics=False) for q in p.traj)
    assert d >= FM.MIN_CLEAR, f"{uci}: the arm is {1000 * d:.2f} mm from a standing piece"
    hd, hk, hwho = _carried_gap(tw, p, ign[0], ign[1:], seen=True)
    assert hd >= FM.MIN_CLEAR, f"{uci}: the carried {ign[0]} is {1000 * hd:.2f} mm from {hwho[2] + ' / ' + hwho[3] if hwho else '?'} at tick {hk}"
    tilt = max(abs(tw.kin.tilt_yaw_deg(q[:5])[0]) for q, k in zip(p.traj, p.kinds) if k != "move")
    assert tilt <= 15.05, f"{uci}: the jaw tilts {tilt:.2f} deg"


def test_d8f6_plans_inside_the_rigs_search_budget_and_stays_clear(long_twin, monkeypatch):
    """#578: with the grasp poses that lift tried first (calib/fastmove_poses_long.json) the queen's d8f6 plans inside the rig's 2.5 s search budget
    (cold grasp-IK memo), every tick clean for the arm and the carried piece. Its motion time is reported against the 10 s cap in the message."""
    fen, uci = NEAR_BASE[0]
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 2.5)
    FM._IK_MEMO.clear()
    cfg, tw = long_twin
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    p = _plan(cfg, tw, fen, uci)
    ign = _moved_bodies(tw, board, mv)
    d = min(tw.mo.cl.min_dist(q, ignore=ign, floor=False, statics=False) for q in p.traj)
    hd, hk, hwho = _carried_gap(tw, p, ign[0], ign[1:], seen=True)
    assert d >= FM.MIN_CLEAR and hd >= FM.MIN_CLEAR, f"{uci}: arm {1000 * d:.2f} mm, carried piece {1000 * hd:.2f} mm from a standing piece (motion {p.duration_s:.1f} s, cap {FM.CAP_S:.0f} s)"


@pytest.mark.parametrize("fen,uci", NEAR_BASE)
def test_the_rank_8_moves_next_to_the_base_move_within_the_cap_and_stay_clear_within_15_deg(long_twin, monkeypatch, fen, uci):
    """#578 (b): d8f6 and f8c5 plan, but the plan moves for ~16 s, over the 10 s cap (fast_cap_s) that a match enforces with no slow planner behind it.
    Within the cap, with every tick clear for the arm and the carried piece and the jaw within 15 deg (0.05 deg of IK rounding) but the transit."""
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 2.5)          # the rig's search budget, on a cold grasp-IK memo: the table's first pose is the plan
    FM._IK_MEMO.clear()
    cfg, tw = long_twin
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    p = _plan(cfg, tw, fen, uci)
    ign = _moved_bodies(tw, board, mv)
    d = min(tw.mo.cl.min_dist(q, ignore=ign, floor=False, statics=False) for q in p.traj)
    hd, hk, hwho = _carried_gap(tw, p, ign[0], ign[1:], seen=True)
    tilt = max(abs(tw.kin.tilt_yaw_deg(q[:5])[0]) for q, k in zip(p.traj, p.kinds) if k != "move")
    assert d >= FM.MIN_CLEAR and hd >= FM.MIN_CLEAR and tilt <= 15.05, f"{uci}: arm {1000 * d:.2f} mm, carried piece {1000 * hd:.2f} mm, tilt {tilt:.2f} deg"
    assert p.duration_s <= FM.CAP_S, f"{uci}: the plan moves for {p.duration_s:.1f} s, over the {FM.CAP_S:.0f} s cap"


@pytest.mark.xfail(strict=True, reason="#542: e8g8 (the king's lift next to the base) needs ~80-110 s of search on a cold memo, not the rig's 2.5 s: the move is made by hand")
def test_e8g8_plans_inside_the_rigs_search_budget(long_twin, monkeypatch):
    """#542: the same bar as d8f6 (#578): from a cold grasp-IK memo e8g8 plans inside the rig's 2.5 s search budget. It does not yet (the king's lift
    searches ~80-110 s: diag runs 48218867654 / 48218873277), so the test fails fast and is a strict xfail; it XPASSes, and fails the suite, the
    day the plan is fast: then remove the mark."""
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 2.5)
    FM._IK_MEMO.clear()
    cfg, tw = long_twin
    _plan(cfg, tw, OPEN_B, "e8g8")


@pytest.mark.parametrize("fen,uci", SCAN_CASES)
def test_a_plan_that_plans_keeps_the_arm_clear_of_every_standing_piece_at_every_tick(long_twin, fen, uci):
    cfg, tw = long_twin
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    p = _plan(cfg, tw, fen, uci)
    ign = _moved_bodies(tw, board, mv)
    # the carried piece too (#579): the planner's clearance check has to look at it, not only at the arm
    hd, hk, hwho = _carried_gap(tw, p, ign[0], ign[1:])
    assert hd >= 0.0, (f"{uci}: the carried {ign[0]} overlaps {hwho[2] + ' / ' + hwho[3] if hwho else '?'} by {-1000 * hd:.2f} mm at tick {hk} "
                       f"of {len(p.traj)}")
    worst = (1e9, None, None)
    for i, q in enumerate(p.traj):
        d, who = tw.mo.cl.min_dist(q, ignore=ign, detail=True, floor=False, statics=False)       # the arm and jaw against the pieces only
        if d < worst[0]:
            worst = (d, i, who)
    d, i, who = worst
    assert d >= FM.MIN_CLEAR, (f"{uci}: tick {i} of {len(p.traj)} ({p.kinds[i]}) is {1000 * d:.2f} mm from "
                               f"{who[2] + ' / ' + who[3] if who else '?'}; the planner's bound is {1000 * FM.MIN_CLEAR:.1f} mm")


def test_the_visible_range_is_the_contact_margin_less_the_perception_inflation(long_twin):
    """What a path check may trust of a reading (#579): the arm geoms' contact margin, and k x sigma less when pieces are perceived."""
    cfg, tw = long_twin
    cl, w = tw.mo.cl, tw.w
    assert cl.visible_range() == pytest.approx(cl.contact_margin) and cl.contact_margin == pytest.approx(0.02)
    saved = getattr(w, "perceived", None)
    try:
        w.perceived, w.perceived_k = {"b_K_0": (0.0, 0.0, 0.003), "b_Q_0": (0.0, 0.0, 0.001)}, 2.0
        assert cl.visible_range() == pytest.approx(0.02 - 2.0 * 0.003)
        assert cl.visible_range(inflate=False) == pytest.approx(0.02)
        w.perceived = {"b_K_0": (0.0, 0.0, 0.02)}
        assert cl.visible_range() == 0.0                               # never negative
    finally:
        w.perceived = saved


@pytest.mark.parametrize("floor_in_model", [True, False], ids=["floor_on", "floor_off"])
def test_d1e2_keeps_clear_of_the_king_with_the_floor_on_or_off(long_twin, monkeypatch, floor_in_model):
    """With IK_FLOOR_IN_MODEL=0 a reading far from every piece is 1.0, not the floor's 0.05: the skip must not run to the end of the path."""
    from ik_chess import motion
    monkeypatch.setattr(motion, "FLOOR_IN_MODEL", floor_in_model)
    cfg, tw = long_twin
    fen, uci = SCAN_CASES[6]
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    p = _plan(cfg, tw, fen, uci)
    ign = _moved_bodies(tw, board, mv)
    d = min(tw.mo.cl.min_dist(q, ignore=ign, floor=False, statics=False) for q in p.traj)
    assert d >= FM.MIN_CLEAR, f"{uci}: {1000 * d:.2f} mm from a piece"
