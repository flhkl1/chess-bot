"""The long arm's fast mover (fastmove.py) and its Hands (match/hands.py FastHands), no MuJoCo: fake twins whose joint 1 is the height.
  * the per-tick segment kinds its plans carry, so the replayer's grasp corrections run on them as on the Motion planner's plans
    (the grasp trim, the pre-close settle, the pre-release hold: 12-07, the misses at d5 and g1 were blamed on missing kinds);
  * the way back to rest after a stop (escape, FastHands.recover): 12-07, 2. c4, a #538 stall in the transit home with the move done and
    the jaw empty asked for a "straight way up out of the grasp" at the edge of the reach, found none, and the self-play game died."""
import types
from itertools import groupby

import chess
import numpy as np
import pytest

from real import fastmove as FM
from real.match import hands as H
from real.match.contracts import Stop
from real.phases import plan_phases
from real.safety import SafetyAbort
from real.tests.test_safety_replay import DroopDriver, tcp_z, trim_replayer
from real.twin import Plan

G_OPEN, G_DEEP, G_HOLD, G_PIECE = 0.3, 0.0, 0.035, 0.12      # rad: the jaw open, the plan's deepest close, its hold, where a piece stops it


@pytest.fixture(autouse=True)
def _slow_joints():
    """Sections timed at 20 deg/s (the replayer's default limits; set_speeds is what FastHands does with the rig's caps)."""
    FM.set_speeds(types.SimpleNamespace(joint_speed_dps=[20.0] * 5))
    yield
    FM.set_speeds(None)


def _q(h, pan=0.0):
    return np.array([pan, h, 0.0, 0.0, 0.0])


def pick_place(q_s, pick=0.1, place=0.15, hover=0.4, carry=0.45, pan=0.3):
    """One job as fastmove._plan_job returns it, built by the same row builders: section A from q_s across to the hover and down the
    column onto the grasp (joint 1 = 0.3 m x the TCP height in tcp_z), settle, close, hold; B up, across (the pan), down onto the place,
    settle, open; C up. -> (rows (n, 6), kinds, checkpoints)."""
    q_s = np.asarray(q_s, float)
    p0 = float(q_s[0])
    qa = [_q(0.43, p0), _q(hover, p0), _q(0.3, p0), _q(0.2, p0), _q(0.13, p0), _q(pick, p0)]
    rows_a, kinds_a, ck = FM._pick_rows(q_s, qa, 2, len(qa), G_OPEN, G_DEEP, G_HOLD, "w_N_0", g_pre=0.15)
    qb = [_q(0.2, p0), _q(carry, p0), _q(carry, p0 + pan), _q(0.2, p0 + pan), _q(place, p0 + pan)]
    qc = [_q(0.25, p0 + pan), _q(hover, p0 + pan)]
    rows_b, kinds_b = FM._place_rows(qa[-1], qb, qc, G_DEEP, G_OPEN)
    return np.r_[rows_a, rows_b], kinds_a + kinds_b, ck


def _fake_plan_job(tw, L, q_start, src, dst, name, band, ignore, joint_start=False):
    return pick_place(q_start)


def _plan_twin():
    sq2name = {chess.square_name(s): f"p_{chess.square_name(s)}" for s in chess.SQUARES}
    L = types.SimpleNamespace(top_max=0.0, tallest=0.053, tray_slot=lambda rk, idx: (0.1, 0.4, 0.0), square_xy=lambda sq: np.zeros(2), top_at=lambda xy: 0.0)
    kin = types.SimpleNamespace(fk=lambda q5: (np.array([0.0, 0.2, 0.3 * q5[1]]),), pan_xy=np.zeros(2))
    return types.SimpleNamespace(L=L, kin=kin, _begin=lambda q, b: None, w=types.SimpleNamespace(tray_next=[0], qadr={}),
                                 mo=types.SimpleNamespace(cl=types.SimpleNamespace(_sync=lambda pd: {})),      # plan() models the moved pieces in the clearance (#581)
                                 player=types.SimpleNamespace(sq2name=sq2name))


def _to_rest(tw, q_from, q_to, ign=()):
    S = FM._section([np.asarray(q_from, float)[:5], np.asarray(q_to, float)[:5]], t_min=0.3)
    return np.c_[S, np.full(len(S), q_to[5])][1:], None


def test_a_fast_capture_plan_carries_a_kind_per_tick_in_the_replayers_layout(monkeypatch):
    """2...dxc4 as one fast plan: the white pawn to the tray, the d5 pawn to c4, back to rest. Every tick has a kind (len == len(traj): the
    replayer's grasp gate), each job is move (transit) -> approach (the hover down the column, the settle, the close, the hold) -> carry
    (up, across, down, the settle, the release) -> retreat, the grasp checkpoint is the approach's last tick, and the phases tag the bottom
    of each descent 'descent', the checkpoint 'close', the place before the jaw opens 'place' then 'release'."""
    monkeypatch.setattr(FM, "_plan_job", _fake_plan_job)
    monkeypatch.setattr(FM, "_to_pose", _to_rest)
    board = chess.Board("rnbqkbnr/ppp1pppp/8/3p4/2P5/8/PP1PPPPP/RNBQKBNR b KQkq - 0 2")
    rest = np.r_[_q(0.6), G_OPEN]
    p = FM.plan(_plan_twin(), board, chess.Move.from_uci("d5c4"), rest, q_end=rest, cap_s=None)
    assert p.kinds is not None and len(p.kinds) == len(p.traj)
    assert [k for k, _ in groupby(p.kinds)] == ["move", "approach", "carry", "retreat"] * 2 + ["move"]
    assert len(p.checkpoints) == 2
    ph = plan_phases(p, lambda q5: float(tcp_z(q5)[2]))
    for c, _, _ in p.checkpoints:
        assert p.kinds[c] == "approach" and p.kinds[c + 1] == "carry"
        assert ph[c] == "close" and ph[c - 1] == "descent" and ph[c + 1] == "lift"
        a = c
        while p.kinds[a - 1] == "approach":
            a -= 1                                                    # the first tick of this approach: the hover
        still = [i for i in range(a + 1, c) if np.allclose(p.traj[i], p.traj[i - 1])]
        assert still and all(ph[i] == "descent" for i in still), "the still ticks at the bottom of the descent are the 'descent' phase"
    rel = [k for k in range(len(p.traj) - 1) if ph[k] == "place" and ph[k + 1] == "release" and p.kinds[k] == "carry"]
    assert len(rel) == 2, "each place has its pre-release tick (place_trim holds there)"
    assert "retreat" in ph


class _PieceStick(DroopDriver):
    """Settles `droop` short of the command; at the grasp (from the tick the command comes down to it until the lift takes it 0.1 rad
    higher) stiction stops joint 1 `stuck` short of the grasp however hard the trim pushes (StickDriver, released for the carry); a piece
    stops the jaw at G_PIECE."""

    def __init__(self, q0, grasp=0.1, stuck=np.deg2rad(0.4), droop=np.deg2rad(1.66)):
        super().__init__(q0, droop=droop)
        self.grasp, self.stuck, self.down, self.left = grasp, stuck, False, False

    def send_q(self, q6):
        super().send_q(q6)
        self.down = self.down or q6[1] <= self.grasp + 1e-9
        self.left = self.left or (self.down and q6[1] > self.grasp + 0.1)
        if self.down and not self.left:
            self.q[1] = min(self.q[1], self.grasp - self.stuck)
        self.q[5] = max(self.q[5], G_PIECE)
        self.history[-1] = self.q.copy()


class _PieceDroop(DroopDriver):
    def send_q(self, q6):
        super().send_q(q6)
        self.q[5] = max(self.q[5], G_PIECE)
        self.history[-1] = self.q.copy()


def _fast_plan(q_s):
    rows, kinds, ck = pick_place(q_s)
    return Plan("fast g1f3", np.r_[np.asarray(q_s, float)[None], rows], FM.DT, checkpoints=[(1 + i, h, lab) for i, h, lab in ck],
                kinds=["move"] + kinds)


def _first_close(sent):
    return int(np.argmax(np.asarray(sent)[:, 5] < G_OPEN - 1e-6))


@pytest.mark.parametrize("settle", [0, 150])
def test_a_fast_grasp_gets_the_preclose_settle_and_the_grasp_trim(settle):
    """12-07, g1: does the fast pick wait at the bottom of the descent for the trim (preclose_settle_ticks) and trim there (grasp_trim)? With
    the settle the schedule holds until the arm is on the grasp (to the stiction's 0.4 deg) and only then closes; without it the jaw closes
    after the plan's own 0.35 s."""
    q_s = np.r_[_q(0.6), G_OPEN]
    plan = _fast_plan(q_s)
    i_close = _first_close(plan.traj)
    d = _PieceStick(plan.traj[0])
    r = trim_replayer(d, grasp_trim=True)
    r.trim_keep_close, r.preclose_settle_ticks = True, settle
    checks = r.run(plan)
    assert checks and checks[0][1], "the fast grasp's checkpoint passes on a piece"
    k = _first_close(d.sent)
    err = np.degrees(0.1 - np.array(d.history)[k - 1, 1])
    if settle:
        assert any(e.get("event") == "pre_close" for e in r.trim_log), "no pre-close settle on a fast grasp"
        assert k > i_close, "the schedule did not wait at the bottom of the descent"
        assert err < 0.5, f"the jaw closed with the arm {err:.2f} deg off the grasp"
    else:
        assert not any(e.get("event") == "pre_close" for e in r.trim_log)
        assert k == i_close
    assert np.abs(np.degrees(0.1 - np.array(d.history)[k:k + 20, 1])).max() < err + 0.1, "the correction bled off while the jaw closed"


def test_a_fast_place_gets_the_prerelease_hold():
    """The arm stands 1 deg above its command (every long-arm place stood 4-6 mm high): with place_trim the fast place holds at its last
    place tick until the trim has the arm on the place, then the jaw opens."""
    q_s = np.r_[_q(0.6), G_OPEN]
    plan = _fast_plan(q_s)
    d = _PieceDroop(plan.traj[0], droop=-np.deg2rad(1.0))
    r = trim_replayer(d, place_trim=True)
    r.run(plan)
    assert any(e.get("event") == "pre_release" for e in r.trim_log), "no pre-release hold on a fast place"
    sent = np.asarray(d.sent)
    closed = int(np.argmax(sent[:, 5] <= G_DEEP + 1e-9))
    k = closed + int(np.argmax(sent[closed:, 5] > G_DEEP + 0.01))            # the release begins
    off = np.degrees(np.array(d.history)[k - 1, 1] - 0.15)
    assert abs(off) < 0.3, f"the jaw opened with the arm {off:.2f} deg off the place"


# ---- the way back to rest -------------------------------------------------------------------------------------------------------------
class _Kin:
    """Joint 1 IS the TCP height over the board (m), the jaw vertical; no IK above `reach_z` (the edge of the reach: 12-07, 'point 6/7:
    tilt 1.8 deg')."""
    pan_xy = np.zeros(2)

    def __init__(self, reach_z=None):
        self.reach_z = reach_z

    def fk(self, q5):
        return (np.array([0.0, 0.3, float(q5[1])]),)

    def tilt_yaw_deg(self, q5):
        return 0.0, 0.0

    def solve(self, p, yaw, tilt, q, iters=40):
        out = np.asarray(q, float)[:5].copy()
        out[1] = p[2]
        far = self.reach_z is not None and p[2] > self.reach_z + 1e-9
        return out, (0.0004 if far else 0.0), (1.8 if far else 0.0), 0.0


def _escape_twin(reach_z=None, blocked=lambda row: False):
    cl = types.SimpleNamespace(min_dist=lambda row, ignore=(), detail=False, exact=False: ((-0.002, ("", "", "arm", "w_P_2")) if blocked(row) else (0.05, None)))
    return types.SimpleNamespace(kin=_Kin(reach_z), L=types.SimpleNamespace(top_max=0.0, tallest=0.053), _begin=lambda q, b: None,
                                 mo=types.SimpleNamespace(g_for_gap=lambda gap: 0.6, cl=cl), player=types.SimpleNamespace(sq2name={}))


REST = np.array([0.6, 0.23, 0.0, 0.0, 0.0, 0.2])


def test_escape_from_the_transit_home_is_a_checked_move_to_rest_not_a_rise():
    """12-07, 2. c4: the stall stopped the transit home 200 mm over the board, the jaw empty; a 6 cm rise there has no IK. Not a grasp:
    the checked joint move to rest, from where the arm stands (it used to raise FastPlanError and kill the game)."""
    q_now = np.array([0.2, 0.20, 0.0, 0.0, 0.0, 0.25])
    p = FM.escape(_escape_twin(reach_z=0.21), chess.Board(), q_now, REST)
    assert np.allclose(p.traj[0], q_now) and np.allclose(p.traj[-1], REST, atol=1e-6)
    assert len(p.kinds) == len(p.traj) and set(p.kinds) == {"move"}
    assert p.traj[:, 1].max() <= max(q_now[1], REST[1]) + 1e-6, "no rise from up there"


def test_escape_out_of_a_grasp_opens_the_jaw_and_rises_up_the_column_first():
    q_now = np.array([0.2, 0.03, 0.0, 0.0, 0.0, -0.1])               # the jaw closed on nothing 30 mm over the board
    p = FM.escape(_escape_twin(), chess.Board(), q_now, REST)
    opened = int(np.argmax(p.traj[:, 5] >= 0.6 - 1e-9))
    assert opened > 0 and np.allclose(p.traj[:opened + 1, :5], q_now[:5]), "the jaw opens where the arm stands"
    top = q_now[1] + FM.COLUMN + 0.03
    risen = int(np.argmax(p.traj[:, 1] >= top - 1e-6))
    assert risen > opened and np.allclose(p.traj[opened:risen + 1, 0], q_now[0]), "straight up before anything turns"
    assert np.allclose(p.traj[-1], REST, atol=1e-6)


def test_escape_out_of_a_grasp_without_a_straight_rise_still_takes_a_checked_way():
    q_now = np.array([0.2, 0.03, 0.0, 0.0, 0.0, -0.1])
    p = FM.escape(_escape_twin(reach_z=0.05), chess.Board(), q_now, REST)
    assert np.allclose(p.traj[-1], REST, atol=1e-6)
    assert p.traj[1:, 5].max() >= 0.6 - 1e-9, "the jaw still opens first"


def test_escape_with_no_clear_way_says_why():
    q_now = np.array([0.2, 0.03, 0.0, 0.0, 0.0, -0.1])
    with pytest.raises(FM.FastPlanError, match="no straight way up out of the grasp .*no clear way back to rest"):
        FM.escape(_escape_twin(reach_z=0.05, blocked=lambda row: row[0] > 0.25), chess.Board(), q_now, REST)


class _Session:
    mode = "full"

    def __init__(self, q, fail=None):
        self.q, self.fail, self.events, self.executed = np.asarray(q, float), fail, [], []
        self.estop = types.SimpleNamespace(reset=lambda: None, tripped=lambda: False)

    def q_now(self):
        return self.q

    def execute(self, plan):
        if self.fail is not None:
            raise self.fail
        self.executed.append(plan.name)
        self.q = np.asarray(plan.traj[-1], float)

    def event(self, kind, **kw):
        self.events.append((kind, kw))


def _hands(session, monkeypatch, escape=None):
    h = H.FastHands.__new__(H.FastHands)
    h.s, h.tw, h.out, h.rest_q, h.look, h.landing, h.cap_s = session, _escape_twin(), lambda *a: None, REST.copy(), None, None, FM.CAP_S
    if escape is not None:
        monkeypatch.setattr(FM, "escape", escape)
    return h


MOVE = chess.Move.from_uci("c2c4")


def test_recover_brings_the_arm_back_to_rest():
    s = _Session([0.2, 0.20, 0.0, 0.0, 0.0, 0.25])
    h = _hands(s, None)
    assert h.recover(chess.Board(), MOVE) == ""
    assert s.executed == ["fast escape"] and h.at_rest()


def _no_way(*a, **k):
    raise FM.FastPlanError("no clear way back to rest: up 0 cm: -2.0 mm (arm / w_P_2)")


def test_recover_with_no_way_back_reports_it_and_does_not_raise(monkeypatch):
    s = _Session([0.2, 0.20, 0.0, 0.0, 0.0, 0.25])
    why = _hands(s, monkeypatch, _no_way).recover(chess.Board(), MOVE)
    assert "no way back to rest" in why and "w_P_2" in why
    assert ("recover", {"uci": "c2c4", "ok": False, "why": why}) in s.events


def test_recover_stopped_on_the_way_reports_it_but_an_estop_stops_the_game(monkeypatch):
    s = _Session([0.2, 0.20, 0.0, 0.0, 0.0, 0.25], fail=SafetyAbort("stall: the arm is 41 mm off its expected pose"))
    assert "stall" in _hands(s, monkeypatch).recover(chess.Board(), MOVE)
    s2 = _Session([0.2, 0.20, 0.0, 0.0, 0.0, 0.25], fail=SafetyAbort("E-STOP pressed"))
    with pytest.raises(Stop):
        _hands(s2, monkeypatch).recover(chess.Board(), MOVE)


def test_a_stop_on_the_way_to_rest_before_a_move_is_a_stuck_move_not_a_crash(monkeypatch):
    s = _Session([0.2, 0.20, 0.0, 0.0, 0.0, 0.25])
    h = _hands(s, monkeypatch)
    h.tw.w = types.SimpleNamespace(capture_order=[])

    def stall(board):
        raise SafetyAbort("stall: the arm is 41 mm off its expected pose beyond the slow droop (limit 40 mm)")
    h.rest = stall
    played = h.play(chess.Board(), chess.Move.from_uci("g1f3"))
    assert not played.done and played.stuck and "on the way to rest" in played.why


# ---- #579: _clear's skip may only trust a reading inside the contact margin ------------------------------------------------------------
class _Cl:
    """min_dist as the planner's Clearance gives it: the nearest piece only while it is inside the arm geoms' contact margin; beyond it 1.0
    (IK_FLOOR_IN_MODEL=0) or the floor plane's 0.05 cap. The arm is joint 0 (m); a piece 10 mm thick stands at x_obstacle."""

    def __init__(self, x_obstacle=None, margin=0.02, floor_cap=None):
        self.x, self.margin, self.floor_cap, self.calls = x_obstacle, margin, floor_cap, 0

    def visible_range(self):
        return self.margin

    def min_dist(self, q, ignore=(), detail=False, exact=False):
        self.calls += 1
        true = np.inf if self.x is None else abs(self.x - float(q[0])) - 0.005
        d = true if true < self.margin else (1.0 if self.floor_cap is None else self.floor_cap)
        return (d, ("arm", "", "piece", "w_K_0") if true < self.margin else (None if self.floor_cap is None else ("floor", "", "wrist", "floor"))) if detail else d


def _approach(n=101, stop=0.1):
    rows = np.zeros((n, 6))
    rows[:, 0] = np.linspace(0.0, stop, n)           # 1 mm per tick, REACH[0] = 0.70 m per rad: the bound counts 0.7 mm per tick
    return rows, ["carry"] * n


@pytest.mark.parametrize("floor_cap", [None, 0.05], ids=["floor_off_reads_1.0", "floor_on_reads_0.05_cap"])
def test_clear_finds_a_piece_the_first_reading_could_not_see(floor_cap):
    """A piece 50 mm ahead is outside the 20 mm margin at tick 0 (the reading is 1.0 or 0.05): the skip may take only the margin's room, so
    the check lands on the contact instead of jumping over the piece (a 49 mm skip ends 15 mm past it) or to the end of the path."""
    rows, kinds = _approach()
    cl = _Cl(x_obstacle=0.05, floor_cap=floor_cap)
    hit = FM._clear(types.SimpleNamespace(mo=types.SimpleNamespace(cl=cl)), rows, kinds, ())
    assert hit is not None, "the path runs through the piece and was passed"
    i, d, kind, who = hit
    assert d < FM.MIN_CLEAR and 0.044 < rows[i, 0] < 0.056


@pytest.mark.parametrize("floor_cap", [None, 0.05])
def test_clear_still_skips_in_the_open(floor_cap):
    rows, kinds = _approach()
    cl = _Cl(x_obstacle=None, floor_cap=floor_cap)
    assert FM._clear(types.SimpleNamespace(mo=types.SimpleNamespace(cl=cl)), rows, kinds, ()) is None
    assert cl.calls < 30, f"{cl.calls} readings for 101 ticks: the skip is gone"


def test_clear_with_no_visible_range_checks_every_tick():
    """A clearance object that cannot say how far its readings reach is checked tick by tick, never skipped."""
    class Blind:
        calls = 0

        def min_dist(self, q, ignore=(), detail=False, exact=False):
            Blind.calls += 1
            return (1.0, None) if detail else 1.0

    rows, kinds = _approach(n=21, stop=0.02)
    assert FM._clear(types.SimpleNamespace(mo=types.SimpleNamespace(cl=Blind())), rows, kinds, ()) is None
    assert Blind.calls == 21


class _HeldCl:
    """A clearance where the arm is clear all along and the carried piece (held= given) meets a piece 10 mm thick at x = 0.05 m: the
    carried piece rides 0.03 m ahead of the arm's joint 0 and shows the piece only inside the contact margin (held_seen)."""
    margin = 0.02

    def __init__(self):
        self.held_calls = self.plain_calls = 0

    def visible_range(self):
        return self.margin

    def min_dist(self, q, held=None, rel=None, ignore=(), detail=False, held_seen=False, exact=False):
        if held is None:
            self.plain_calls += 1
            return (1.0, None) if detail else 1.0
        assert held_seen and rel is not None, "a held reading without the margin sees a piece only on overlap"
        self.held_calls += 1
        true = abs(0.05 - (float(q[0]) + 0.03)) - 0.005
        d = true if true < self.margin else 1.0
        return (d, ("piece", "w_K_0", "b_Q_0", "w_K_0")) if detail else d


def test_clear_checks_the_carried_piece_on_the_carry_ticks():
    rows, _ = _approach()
    cl = _HeldCl()
    tw = types.SimpleNamespace(mo=types.SimpleNamespace(cl=cl))
    hit = FM._clear(tw, rows, ["carry"] * len(rows), (), held="b_Q_0", rel=np.eye(4))
    assert hit is not None and hit[1] < FM.MIN_CLEAR, "the carried piece went through a standing piece unseen"
    assert 0.014 < rows[hit[0], 0] < 0.026
    assert FM._clear(tw, rows, ["move"] * len(rows), (), held="b_Q_0", rel=np.eye(4)) is None, "off the carry ticks the piece is not in the jaw"
