"""ACT grasp tooling (src/policy/act_grasp): the demo schedule, the dataset checks and the grasp stop rule.
No hardware, no LeRobot, no torch."""

import collections
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "policy" / "act_grasp"))
import check_dataset as C  # noqa: E402
import schedule as S  # noqa: E402
from grasp_rollout import GraspDoneDetector  # noqa: E402

NAMES = ["shoulder_pan.pos", "shoulder_lift.pos", "elbow_flex.pos", "wrist_flex.pos", "wrist_roll.pos", "gripper.pos"]


# ---------------------------------------------------------------- schedule
@pytest.fixture(scope="module")
def rows():
    return S.generate()


def test_schedule_size_and_blocks(rows):
    assert len(rows) == 240
    assert [r["episode"] for r in rows] == list(range(1, 241))
    bl = S.blocks(rows)
    assert len(bl) == 24
    for first, last, piece, color, _ in bl:
        block = rows[first - 1:last]
        assert {r["piece"] for r in block} == {piece} and {r["color"] for r in block} == {color}


def test_each_piece_crosses_offset_colour_neighbours_once_per_round(rows):
    for rnd in (1, 2):
        for piece in S.PIECES:
            combos = [(r["offset_5mm"], r["color"], r["neighbors"]) for r in rows if r["round"] == rnd and r["piece"] == piece]
            assert len(combos) == 20 and len(set(combos)) == 20


def test_round1_covers_every_factor_pair_at_least_3_times(rows):
    for (a, b), (cov, tot, lo, _) in S.coverage(S.select(rows, {1})).items():
        assert cov == tot, (a, b)
        assert lo >= 3, (a, b, lo)


def test_only_training_squares_and_knight_facings(rows):
    assert {r["square"] for r in rows} == set(S.TRAIN_SQUARES)
    assert not set(S.TRAIN_SQUARES) & set(S.HELDOUT_SQUARES)
    for r in rows:
        assert (r["knight_faces"] != "") == (r["piece"] == "knight")


def test_generation_is_deterministic():
    assert S.generate() == S.generate()


def test_subset_takes_first_n_of_each_block(rows):
    idx = S.subset(S.select(rows, {1}), 5)
    assert len(idx) == 60
    assert idx[:6] == [0, 1, 2, 3, 4, 10]
    assert max(idx) < 120


def test_committed_schedule_matches_the_generator(rows):
    on_disk = S.load()
    assert [(r["episode"], r["piece"], r["color"], r["square"], r["offset_5mm"], r["neighbors"]) for r in on_disk] == \
           [(r["episode"], r["piece"], r["color"], r["square"], r["offset_5mm"], r["neighbors"]) for r in rows]


def test_eval_schedule_mixes_heldout_and_training_squares():
    ev = S.generate_eval()
    kinds = collections.Counter(r["kind"] for r in ev)
    assert kinds == {"heldout": 15, "train": 15}
    for r in ev:
        assert r["square"] in (S.HELDOUT_SQUARES if r["kind"] == "heldout" else S.TRAIN_SQUARES)
    for kind in ("heldout", "train"):
        assert {r["piece"] for r in ev if r["kind"] == kind} == set(S.PIECES)
    assert sorted(r["trial"] for r in ev) == list(range(1, 31))


# ---------------------------------------------------------------- dataset checks
def episode(fps=30, seconds=10, grip_open=40.0, grip_closed=15.0, still_tail=True, start_pan=0.0):
    """A plausible demo: hover, descend + close (first 60%), lift, hold."""
    n = int(fps * seconds)
    t = np.linspace(0, 1, n)
    st = np.zeros((n, 6))
    st[:, 0] = start_pan
    st[:, 1] = -20 + 15 * np.clip(t / 0.5, 0, 1) - 8 * np.clip((t - 0.6) / 0.25, 0, 1)   # down, then up
    st[:, 2] = 30 - 10 * np.clip(t / 0.5, 0, 1)
    st[:, 5] = np.where(t < 0.4, grip_open, np.where(t < 0.55, grip_open + (grip_closed - grip_open) * (t - 0.4) / 0.15, grip_closed))
    if not still_tail:
        st[-int(0.7 * fps):, 1] += np.linspace(0, 6, int(0.7 * fps))
    return st


def test_good_episode_has_no_flags():
    rs = [C.analyse_episode(episode(), 30, NAMES) for _ in range(4)]
    C.flag_episodes(rs)
    assert all(r["flags"] == [] for r in rs)
    assert rs[0]["grip_delta"] == pytest.approx(-25.0)


def test_grasp_measured_from_the_widest_opening_when_the_demo_starts_closed():
    st = episode(grip_open=13.0, grip_closed=4.0)          # the pilot's pawn: closed 1 -> open 13 -> on the pawn 4
    st[:15, 5] = 1.0
    r = C.analyse_episode(st, 30, NAMES)
    assert r["grip_open"] == pytest.approx(13.0) and r["grip_delta"] == pytest.approx(-9.0)
    C.flag_episodes([r])
    assert not any("barely moved" in f for f in r["flags"])


def test_flags_moving_end_short_episode_and_open_gripper():
    rs = [C.analyse_episode(episode(), 30, NAMES) for _ in range(3)]
    rs.append(C.analyse_episode(episode(still_tail=False), 30, NAMES))
    rs.append(C.analyse_episode(episode(seconds=2), 30, NAMES))
    rs.append(C.analyse_episode(episode(grip_closed=36.0), 30, NAMES))
    rs.append(C.analyse_episode(episode(seconds=20), 30, NAMES))
    C.flag_episodes(rs)
    assert any("not still" in f for f in rs[3]["flags"])
    assert any("short" in f for f in rs[4]["flags"])
    assert any("barely moved" in f for f in rs[5]["flags"])
    assert any("time cap" in f for f in rs[6]["flags"])


def test_start_pose_outlier_on_same_square():
    rs = []
    for k in range(5):
        r = C.analyse_episode(episode(start_pan=40.0 if k == 4 else 0.0), 30, NAMES)
        r["square"] = "e5"
        rs.append(r)
    C.flag_episodes(rs)
    assert any("start pose" in f for f in rs[4]["flags"])
    assert not any("start pose" in f for r in rs[:4] for f in r["flags"])


def test_compare_ik_inside_and_outside_the_demo_spread():
    rs = []
    for k in range(6):
        r = C.analyse_episode(episode(start_pan=float(k % 3)), 30, NAMES)
        r["square"] = "d4"
        rs.append(r)
    stats = C.start_pose_stats(rs, NAMES)
    near = stats["d4"][0].copy()
    far = near.copy()
    far[1] += 20.0
    ok = {n: k for _, n, _, _, _, k in C.compare_ik(stats, {"d4": near}, NAMES)}
    bad = {n: k for _, n, _, _, _, k in C.compare_ik(stats, {"d4": far}, NAMES)}
    assert all(ok.values())
    assert not bad["shoulder_lift.pos"] and bad["shoulder_pan.pos"]
    assert C.compare_ik(stats, {"h8": near}, NAMES)[0][-1] is False


# ---------------------------------------------------------------- grasp stop rule
def tick(det, grip, grip_cmd, lift=0.0, wobble=0.0):
    s = {f"{j}.pos": 0.0 for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")}
    s["shoulder_lift.pos"] = lift + wobble
    s["gripper.pos"] = grip
    a = dict(s)
    a["gripper.pos"] = grip_cmd
    return det.update(s, a)


def status(det, *a, **k):
    return tick(det, *a, **k)[0]


def test_detector_done_after_grasp_lift_and_hold():
    det = GraspDoneDetector(fps=30, closed_is="low")
    for _ in range(10):
        assert status(det, 40, 40) == "running"           # hovering, open
    for g in np.linspace(40, 20, 15):
        assert status(det, g, g - 1) == "running"          # closing freely (command just ahead, same speed)
    assert det.contact is None
    for _ in range(3):
        tick(det, 20, 5)                                   # blocked by the piece: commanded 5, stuck at 20
    assert det.grasped and det.contact == 20
    for lift in np.linspace(0, 6, 20):
        assert status(det, 20, 5, lift) == "running"       # lifting: moving, not done
    out = [status(det, 20, 5, 6.0) for _ in range(20)]     # holding still
    assert out[-1] == "done"


def test_detector_holds_the_jaw_at_contact_plus_squeeze():
    det = GraspDoneDetector(fps=30, closed_is="low", squeeze=2.0)
    assert tick(det, 40, 40)[1] == 40                      # before contact: the policy's command passes through
    for g in np.linspace(40, 22, 10):
        tick(det, g, g - 1)
    for cmd in (10, 5, 0):                                 # the policy keeps squeezing harder
        st, sent = tick(det, 22, cmd)
    assert det.contact == 22
    assert sent == 20.0                                    # held at contact - 2 (closing = lower), not 0
    assert tick(det, 22.3, -5)[1] == 20.0                  # still held while the pads compress a little


def test_detector_ignores_the_servos_late_start():
    det = GraspDoneDetector(fps=30, closed_is="low")
    tick(det, 40, 40)
    for cmd in (38, 36, 34):                               # command starts closing, jaw has not moved yet
        tick(det, 40, cmd)
    assert det.contact is None                             # needs >= 1.5 units of closing before contact counts


def test_detector_not_grasped_when_closing_on_nothing():
    det = GraspDoneDetector(fps=30, closed_is="low")
    tick(det, 40, 40)
    for g in np.linspace(40, 2, 40):
        tick(det, g, g)                                    # follows the command all the way: nothing in the jaws
    for _ in range(30):
        assert status(det, 2, 2) == "running"
    assert not det.grasped and det.contact is None


def test_detector_needs_lift_before_done():
    det = GraspDoneDetector(fps=30, closed_is="low")
    tick(det, 40, 40)
    for g in np.linspace(40, 20, 10):
        tick(det, g, g)
    for _ in range(10):
        tick(det, 20, 5)
    assert det.grasped
    assert all(status(det, 20, 5, 0.0) == "running" for _ in range(40))   # grasped but never lifted


def test_detector_high_closed_direction():
    det = GraspDoneDetector(fps=30, closed_is="high", squeeze=2.0)
    tick(det, 10, 10)
    for g in np.linspace(10, 30, 10):
        tick(det, g, g)
    for _ in range(10):
        st, sent = tick(det, 30, 45)                       # commanded further closed (higher), stuck at 30
    assert det.grasped and sent == 32.0


# ---------------------------------------------------------------- IK bridge (hardware-free parts)
def test_clamp_step_limits_each_joint():
    from ikbridge import clamp_step

    last = {"a.pos": 0.0, "b.pos": 10.0}
    out = clamp_step({"a.pos": 5.0, "b.pos": 9.5}, last, 1.5)
    assert out == {"a.pos": 1.5, "b.pos": 9.5}
    assert clamp_step({"a.pos": -9.0}, last, 1.5)["a.pos"] == -1.5


def test_handover_match_needs_every_joint_close():
    from ikbridge import joint_gaps, matched

    f = {f"{m}.pos": 0.0 for m in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")}
    lead = dict(f)
    assert matched(joint_gaps(lead, f))
    lead["elbow_flex.pos"] = 7.0
    assert not matched(joint_gaps(lead, f))
    lead["elbow_flex.pos"] = 0.0
    lead["gripper.pos"] = 12.0                     # the gripper gets a wider tolerance
    assert matched(joint_gaps(lead, f))


# ---------------------------------------------------------------- IK hover log -> holds
def test_find_holds_returns_settled_means_of_constant_commands():
    from ik_hover_to_lerobot import find_holds

    t = np.arange(0, 3, 1 / 15)
    cmd = np.zeros((len(t), 6))
    cmd[t >= 1.0, 0] = 0.5                     # a move at t = 1 s ...
    cmd[t >= 1.2, 0] = 0.6                     # ... ramps until 1.2, then holds
    meas = cmd.copy()
    meas[(t >= 1.2) & (t < 1.6), 0] = 0.55     # settling during the first part of the hold
    holds = find_holds(t, cmd, meas, min_hold_s=0.4)
    assert len(holds) == 2
    assert holds[0][2][0] == pytest.approx(0.0)
    assert holds[1][2][0] == pytest.approx(0.6)   # second half of the hold only: already settled


def test_hover_follows_the_runner_config_unless_forced():
    import types

    import ikbridge as B

    calls = []

    class FakeSession:
        def __init__(self, wrist_refine):
            self.cfg = types.SimpleNamespace(wrist_refine=wrist_refine)

        def hover_piece(self, board, sq, xy, piece, height=None, wrist=True):
            calls.append(wrist)
            return xy, {"looks": []}

    pytest.importorskip("chess")
    p = {"square": "d5", "piece": "queen", "colour": "white", "centre_mm": [10.0, 200.0]}
    B.hover_over(FakeSession(False), p, log=lambda *_: None)
    B.hover_over(FakeSession(True), p, log=lambda *_: None)
    B.hover_over(FakeSession(False), p, wrist=True, log=lambda *_: None)
    assert calls == [False, True, True]


# ---------------------------------------------------------------- the live view hands the cameras over (camlock)
def test_session_holds_the_cameras_until_closed(tmp_path, monkeypatch):
    import os

    import ikbridge as B

    B._ik_path()
    from real import camlock, cli

    monkeypatch.setattr(camlock, "PREVIEW_DIR", tmp_path)
    for name in ("LOCK", "LIVE_PID", "PAUSED"):
        monkeypatch.setattr(camlock, name, tmp_path / name)
    held_at_close = []

    class FakeSession:
        def close(self):
            held_at_close.append(camlock.LOCK.exists())

    monkeypatch.setattr(cli, "build", lambda args: FakeSession())
    s = B.open_session()
    assert camlock.LOCK.read_text().split()[0] == str(os.getpid())
    s.close()
    assert held_at_close == [True] and not camlock.LOCK.exists()

    def cannot_open(args):
        raise RuntimeError("cannot open camera")

    monkeypatch.setattr(cli, "build", cannot_open)
    with pytest.raises(RuntimeError):
        B.open_session()
    assert not camlock.LOCK.exists()



# ---------------------------------------------------------------- the leader moves with the arm, then hands over
class FakeLeaderBus:
    def __init__(self, start):
        self.torque, self.goal, self.log = False, dict(start), []

    def sync_write(self, reg, values):
        assert reg == "Goal_Position"
        self.goal = {f"{k}.pos": v for k, v in values.items()}
        self.log.append(("goal", self.torque, dict(self.goal)))

    def enable_torque(self):
        self.torque = True

    def disable_torque(self):
        self.torque = False
        self.log.append(("limp",))


class FakeLeader:
    """A perfect servo: it is wherever its goal is."""

    def __init__(self, start):
        self.bus = FakeLeaderBus(start)

    def get_action(self):
        return dict(self.bus.goal)


def _steps_ok(goals, max_step):
    return all(max(abs(a[k] - b[k]) for k in NAMES) <= max_step + 1e-9 for a, b in zip(goals, goals[1:]))


def test_leader_mirrors_the_ik_commands_rate_limited():
    import types

    from record_from_hover import leader_mirrors_ik

    start = dict(zip(NAMES, [0.0, 150.0, -140.0, 20.0, 5.0, 40.0]))
    leader, sent = FakeLeader(start), []

    class Robot:
        def send_action(self, action):
            sent.append(action)
            return dict(action)

    robot = Robot()
    session = types.SimpleNamespace(driver=types.SimpleNamespace(robot=robot))
    path = [dict(zip(NAMES, [0.5 * i, 150.0 - 2 * i, -140.0 + 3 * i, 20.0, 5.0, 40.0])) for i in range(40)]
    with leader_mirrors_ik(session, leader, max_step_deg=1.0):
        for q in path:
            assert robot.send_action(q) == q                  # the follower still gets exactly what IK sends
    assert sent == path and "send_action" not in vars(robot)  # unhooked afterwards
    log = leader.bus.log
    assert log[0] == ("goal", False, start)                    # torque on where it stands: no jump
    assert _steps_ok([g for _, _, g in log], 1.0) and leader.bus.torque


def test_match_leader_checks_the_match_before_it_goes_limp():
    from record_from_hover import match_leader

    start = dict(zip(NAMES, [0.0, 150.0, -140.0, 20.0, 5.0, 40.0]))
    target = dict(zip(NAMES, [6.0, 10.0, 25.0, 70.0, -3.0, 2.0]))
    leader, asked = FakeLeader(start), []

    class Follower:
        def read(self):
            return dict(target)

    match_leader(leader, Follower(), fps=1000, max_step_deg=1.0, tol_deg=6.0, tol_grip=15.0,
                 out=lambda *_, **__: None, ask=lambda *_: asked.append(leader.bus.torque), settle_s=0)
    log = leader.bus.log
    goals = [g for kind, *rest in log if kind == "goal" for g in [rest[1]]]
    assert log[0] == ("goal", False, start) and _steps_ok(goals, 1.0)
    assert goals[-1] == pytest.approx(target)
    assert asked == [True] and log[-1] == ("limp",) and not leader.bus.torque   # held until matched, then limp


# ---------------------------------------------------------------- the automatic reset
def test_auto_reset_opens_only_after_the_setter_holds_the_piece_then_clears(monkeypatch):
    import ikbridge as B
    import record_from_hover as R

    B._ik_path()
    from real.session import PlanFailed

    log = []

    class Follower:
        def open_jaw(self, fps):
            log.append("open")

    leader = FakeLeader(dict(zip(NAMES, [0.0] * 6)))
    monkeypatch.setattr(B, "clear_board", lambda s: log.append("clear"))
    monkeypatch.setattr(R, "teleop", lambda *a, **k: log.append("teleop"))
    R.auto_reset(None, Follower(), leader, 30, 1.0, mirror=False, ask=lambda *_: log.append("ask"), out=lambda *_: None)
    assert log == ["ask", "open", "clear"]

    def no_way_up(s):
        raise PlanFailed("no path")

    log.clear()
    leader.bus.torque = True
    monkeypatch.setattr(B, "clear_board", no_way_up)
    R.auto_reset(None, Follower(), leader, 30, 1.0, mirror=False, ask=lambda *_: log.append("ask"), out=lambda *_: None)
    assert log == ["ask", "open", "teleop"] and not leader.bus.torque   # by hand, leader limp


# ---------------------------------------------------------------- teleop like lelab: unlimited commands, 30 fps frames
def _teleop_rig(monkeypatch):
    import types

    import ikbridge as B

    sent, frames = [], []

    class Robot:
        config = types.SimpleNamespace(max_relative_target=6.0)

        def send_action(self, a):
            sent.append((dict(a), self.config.max_relative_target))

    class Follower(B.Follower):
        def __init__(self):
            self.robot, self.max_step = Robot(), 1.5
            self.last = dict(zip(NAMES, [0.0] * 6))

        def read(self):
            return dict(self.last)

    class Leader:
        def get_action(self):
            return dict(zip(NAMES, [30.0] * 6))      # far from the follower

    class Keys:
        def __init__(self, prompt=""):
            pass

        def pressed(self):
            return False

    class Dataset:
        def add_frame(self, f):
            frames.append(f)

    monkeypatch.setattr(B, "KeyWaiter", Keys)
    monkeypatch.setattr(B, "frames", lambda s: {})
    monkeypatch.setitem(sys.modules, "lerobot.utils.feature_utils",
                        types.SimpleNamespace(build_dataset_frame=lambda feats, d, prefix: {prefix: d}))
    session = types.SimpleNamespace(estop=types.SimpleNamespace(check=lambda: None))
    return session, Follower(), Leader(), Dataset(), sent, frames


def test_teleop_sends_the_leader_as_is_and_records_at_fps(monkeypatch):
    import record_from_hover as R

    session, follower, leader, dataset, sent, frames = _teleop_rig(monkeypatch)
    n, secs = R.teleop(session, follower, leader, 30, 0.3, dataset)
    assert sent[0][0] == leader.get_action()                     # no rate limit: straight to the leader's pose
    assert all(rel is None for _, rel in sent) and follower.robot.config.max_relative_target == 6.0
    assert len(sent) > 3 * n and n == len(frames)                # commands run far faster than the frames
    assert abs(n - 30 * secs) <= 2                               # frames at 30 per second


def test_teleop_speed_limit_is_optional(monkeypatch):
    import record_from_hover as R

    session, follower, leader, dataset, sent, frames = _teleop_rig(monkeypatch)
    R.teleop(session, follower, leader, 30, 0.1, dataset, max_speed=45.0)
    assert sent[-1][0]["shoulder_pan.pos"] < 30.0 * 0.5          # 45 deg/s for 0.1 s: nowhere near 30 deg yet


# ---------------------------------------------------------------- a refused hover is tried lower, an e-stop is not
def test_refused_hover_is_retried_lower_but_an_estop_is_not():
    import types

    import ikbridge as B

    pytest.importorskip("chess")
    B._ik_path()
    from real.safety import SafetyAbort

    tried = []

    class Session:
        cfg = types.SimpleNamespace(wrist_refine=False)

        def __init__(self, error):
            self.error = error

        def hover_piece(self, board, sq, xy, piece, height=None, wrist=True):
            tried.append(height)
            if height is None:
                raise self.error
            return xy, {"looks": []}

    p = {"square": "b3", "piece": "pawn", "colour": "white", "centre_mm": [50.0, 300.0]}
    B.hover_over(Session(SafetyAbort("trajectory rejected, nothing was moved: joint 3 out of limits")), p,
                 log=lambda *_: None)
    assert tried == [None, 0.085]
    tried.clear()
    with pytest.raises(SafetyAbort):
        B.hover_over(Session(SafetyAbort("E-STOP")), p, log=lambda *_: None)
    assert tried == [None]


# ---------------------------------------------------------------- each saved episode labels itself
def test_saved_episode_appends_its_label_row_after_the_existing_ones(tmp_path):
    import csv

    import record_from_hover as R

    (tmp_path / "meta").mkdir()
    old = ("episode_index,schedule_episode,round,piece,color,square,offset_5mm,knight_faces,neighbors,length_frames,"
           "duration_s,task,session_run,check\n0,1,1,pawn,white,g2,right,,left+right,516,17.2,Pick up the piece,"
           "\"20261121_175546,20261121_183925\",IK hovered g2 = schedule square\n")
    (tmp_path / "meta" / "episode_labels.csv").write_text(old)
    row = {"episode": "5", "round": "1", "piece": "pawn", "color": "white", "square": "b3", "offset_5mm": "left",
           "knight_faces": "", "neighbors": "none", "done": ""}
    R.label_episode(tmp_path, 4, row, 344, 30, "20261121_190000")
    text = (tmp_path / "meta" / "episode_labels.csv").read_text()
    assert text.startswith(old)
    rows = list(csv.DictReader(text.splitlines()))
    assert rows[-1] == {"episode_index": "4", "schedule_episode": "5", "round": "1", "piece": "pawn", "color": "white",
                        "square": "b3", "offset_5mm": "left", "knight_faces": "", "neighbors": "none",
                        "length_frames": "344", "duration_s": "11.47", "task": "Pick up the piece",
                        "session_run": "20261121_190000", "check": "recorded"}
    (tmp_path / "new" / "meta").mkdir(parents=True)
    R.label_episode(tmp_path / "new", 0, row, 30, 30, "r")      # a new file gets the header
    assert (tmp_path / "new" / "meta" / "episode_labels.csv").read_text().startswith("episode_index,schedule_episode")
