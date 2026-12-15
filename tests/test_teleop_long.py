"""teleop_long: the stock-leader -> long-follower wrapper, tested on a mocked bus (no hardware, no sim). Includes the calibration-hazard replay of the operator
trajectory of results/leader_stock/operator_e7e5.npz (angle level; the physics replay is src/robot/arms/leader_stock/replay_leader.py, variants post60_*)."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot" / "arms" / "leader_stock")]
import mock_bus as B  # noqa: E402
import teleop_long as T  # noqa: E402

LEAD = B.stock_calibration()
FOL = B.long_follower_calibration(-60.0)


def chain(phys, mapper=None, follower_cal=FOL):
    """leader at physical angles `phys` -> (mapper or nothing) -> follower; returns (follower physical, events)."""
    ld, fo = B.MockLeader(LEAD), B.MockFollower(follower_cal)
    ld.physical.update(phys)
    act = ld.get_action()
    ev = []
    if mapper is not None:
        act, ev = mapper.map(act, 0.0)
    fo.send_action(act)
    return fo.physical, ev


def test_midpoint_offset_of_the_long_follower():
    m = T.LongFollowerMap(LEAD, FOL)
    assert m.offset_deg["shoulder_lift"] == pytest.approx(-(244.0 * 360 / 4095), abs=0.2)      # (mid_L - mid_F) = (2068 - 2312) ticks = -21.4 deg
    for j in ("shoulder_pan", "elbow_flex", "wrist_flex", "wrist_roll"):
        assert m.offset_deg[j] == 0.0


def test_naive_copy_is_off_by_the_midpoint_shift():
    p, _ = chain({"shoulder_lift": 10.0})
    assert p["shoulder_lift"] - 10.0 == pytest.approx(21.4, abs=0.3)


@pytest.mark.parametrize("lift", [-54.0, -40.0, -39.0, 0.0, 30.0, 60.0, 74.0])      # 95 became 74: the upper soft limit is +75 since #300
def test_with_the_wrapper_the_follower_copies_the_angles(lift):
    m = T.LongFollowerMap(LEAD, FOL)
    p, ev = chain({"shoulder_lift": lift, "shoulder_pan": 20.0, "elbow_flex": -30.0, "wrist_flex": 40.0, "wrist_roll": 12.0}, m)
    assert not ev
    for j, v in (("shoulder_lift", lift), ("shoulder_pan", 20.0), ("elbow_flex", -30.0), ("wrist_flex", 40.0), ("wrist_roll", 12.0)):
        assert p[j] == pytest.approx(v, abs=0.2), j


def test_lift_soft_limit_clips_and_logs():
    m = T.LongFollowerMap(LEAD, FOL)
    p, ev = chain({"shoulder_lift": -70.0}, m)
    assert p["shoulder_lift"] == pytest.approx(-55.0, abs=0.2)
    assert [e.joint for e in ev] == ["shoulder_lift"] and "soft limit" in ev[0].reason
    assert ev[0].sent_deg > ev[0].requested_deg
    p, ev = chain({"shoulder_lift": -54.0}, m)
    assert not ev and p["shoulder_lift"] == pytest.approx(-54.0, abs=0.2)


def test_leader_below_minus_55_is_clamped_and_never_reaches_the_follower():
    """#151: the steel-pin anchor stack touches the upper-arm plates at lift -60 and below: no command below -55 deg may reach the follower."""
    assert T.LIFT_MODEL_LIMITS_DEG[0] == -55.0
    m = T.LongFollowerMap(LEAD, FOL)
    fo = B.MockFollower(FOL); sent = set()
    for lift in (-56.0, -58.0, -60.0, -75.0, -100.0):
        ld = B.MockLeader(LEAD); ld.physical["shoulder_lift"] = lift
        cmd, ev = m.map(ld.get_action()); fo.send_action(cmd)
        assert ev and ev[0].joint == "shoulder_lift"
        assert fo.physical["shoulder_lift"] >= -55.2, lift
        sent.add(round(cmd["shoulder_lift.pos"], 3))
    assert len(sent) == 1                                  # every command below the limit is clamped to the same follower command


def test_lift_upper_limit():
    """#300: no command above +75 deg reaches the follower (the folded corner touches the spring-pin hardware at lift 90 / elbow +95)."""
    assert T.LIFT_MODEL_LIMITS_DEG[1] == 75.0
    m = T.LongFollowerMap(LEAD, FOL)
    p, ev = chain({"shoulder_lift": 104.0}, m)
    assert p["shoulder_lift"] <= 75.2 and ev and ev[0].joint == "shoulder_lift"


def test_other_joints_clip_to_the_followers_calibrated_range():
    m = T.LongFollowerMap(LEAD, FOL)
    lo, hi = m.deg_bounds("elbow_flex")
    act = {f"{j}.pos": 0.0 for j in T.MOTORS}
    act["elbow_flex.pos"] = hi + 10
    cmd, ev = m.map(act)
    assert cmd["elbow_flex.pos"] == pytest.approx(hi) and ev[0].joint == "elbow_flex" and "range_max" in ev[0].reason
    act["gripper.pos"] = 130.0
    cmd, ev = m.map(act)
    assert cmd["gripper.pos"] == 100.0 and any(e.joint == "gripper" for e in ev)


def test_range_min_is_never_written():
    m = T.LongFollowerMap(LEAD, FOL)
    fo = B.MockFollower(FOL)
    before = dict(FOL["shoulder_lift"])
    for lift in (-80, -60, -30, 0, 50):
        ld = B.MockLeader(LEAD); ld.physical["shoulder_lift"] = lift
        cmd, _ = m.map(ld.get_action()); fo.send_action(cmd)
    assert fo.calibration_writes == 0 and FOL["shoulder_lift"] == before
    assert fo.physical["shoulder_lift"] >= -55.2           # and the servo's own limit (the recorded range_min at the post) is a second barrier behind the clip


def test_dry_run_sends_nothing_and_does_not_touch_the_follower():
    class Boom:
        def send_action(self, a): raise AssertionError("dry run must not send")
        def get_observation(self): raise AssertionError("dry run must not read the follower")
    ld = B.MockLeader(LEAD); ld.physical["shoulder_lift"] = -75.0
    lines = []
    res = T.run(ld, Boom(), T.LongFollowerMap(LEAD, FOL), fps=1000, seconds=0.01, log=T.ClipLog(None, lines.append), dry_run=True, echo=lines.append)
    assert res["frames"] >= 1 and res["frames_clipped_per_joint"]["shoulder_lift"] >= 1
    assert any("[clip]" in l for l in lines) and any("CLIP shoulder_lift" in l for l in lines)


def test_live_refuses_to_start_when_the_follower_is_far(tmp_path):
    ld = B.MockLeader(LEAD)
    fo = B.MockFollower(FOL, present={**{m: 0.0 for m in B.MOTORS}, "elbow_flex": 70.0})
    with pytest.raises(RuntimeError, match="refusing to start"):
        T.run(ld, fo, T.LongFollowerMap(LEAD, FOL), fps=1000, seconds=0.01, dry_run=False)
    assert fo.sent == []


def test_live_cli_needs_the_explicit_flag(capsys):
    with pytest.raises(SystemExit):
        T.main(["--leader-port", "x", "--leader-id", "a", "--follower-id", "b_long", "--follower-port", "y"])
    assert "--i-am-at-the-robot" in capsys.readouterr().err


def test_clip_log_file(tmp_path):
    p = tmp_path / "c.jsonl"
    ld = B.MockLeader(LEAD); ld.physical["shoulder_lift"] = -80.0
    T.run(ld, None, T.LongFollowerMap(LEAD, FOL), fps=1000, seconds=0.01, log=T.ClipLog(p, lambda *_: None), dry_run=True, echo=lambda *_: None)
    rows = [__import__("json").loads(l) for l in p.read_text().splitlines()]
    assert rows and rows[0]["joint"] == "shoulder_lift" and rows[0]["sent_deg"] > rows[0]["requested_deg"]


OP = ROOT / "results" / "leader_stock" / "operator_e7e5.npz"


@pytest.mark.skipif(not OP.exists(), reason="operator trajectory not in this checkout")
def test_calibration_hazard_replay_at_angle_level():
    """The operator's e7e5 angles on the follower recorded naively (post at -60) vs through the wrapper."""
    q = np.load(OP)["q_cmd"][:, :5]
    phys = B.physical_deg_from_model_rad(q)
    m = T.LongFollowerMap(LEAD, FOL)
    ld = B.MockLeader(LEAD)
    naive, fixed = B.MockFollower(FOL), B.MockFollower(FOL)
    nerr, ferr, clips = [], [], 0
    for row in phys[::5]:
        for j, v in zip(B.ARM, row):
            ld.physical[j] = v
        act = ld.get_action()
        naive.send_action(act)
        cmd, ev = m.map(act); clips += len(ev); fixed.send_action(cmd)
        nerr.append(abs(naive.physical["shoulder_lift"] - row[1])); ferr.append(max(abs(fixed.physical[j] - v) for j, v in zip(B.ARM, row)))
    assert max(nerr) > 15.0          # the hazard: the naive follower's lift is ~21 deg off
    assert max(ferr) < 0.2           # fixed: only quantisation
    assert clips == 0                # the e7e5 plan never touches a limit (deepest lift -28.6 deg)


def test_start_check_reports_a_trim_and_sends_nothing():
    ld = B.MockLeader(LEAD)
    fo = B.MockFollower(FOL)
    fo.physical["wrist_flex"] = 1.0           # the follower is 1 deg off from the leader's pose: a residual to trim
    r = T.start_check(ld, fo, T.LongFollowerMap(LEAD, FOL))
    assert r["deviation_deg"]["wrist_flex"] == pytest.approx(1.0, abs=0.15)
    assert abs(r["deviation_deg"]["shoulder_lift"]) < 0.15 and fo.sent == []
    tr = T.LongFollowerMap(LEAD, FOL, {"wrist_flex": r["suggested_trim"]["wrist_flex"]})
    assert abs(T.start_check(ld, fo, tr)["deviation_deg"]["wrist_flex"]) < 0.15


def test_cli_dry_run_never_touches_the_follower_class(tmp_path, monkeypatch, capsys):
    """main() with --dry-run on fake lerobot modules: the leader is read, the follower module is never even imported."""
    import json
    import types
    (tmp_path / "teleoperators" / "so_leader").mkdir(parents=True); (tmp_path / "robots" / "so_follower").mkdir(parents=True)
    (tmp_path / "teleoperators" / "so_leader" / "L.json").write_text(json.dumps(LEAD))
    (tmp_path / "robots" / "so_follower" / "F_long.json").write_text(json.dumps(FOL))

    class FakeLeader(B.MockLeader):
        is_calibrated = True
        def __init__(self, cfg):
            super().__init__(LEAD); self.physical["shoulder_lift"] = -70.0
        def connect(self, calibrate=True): assert calibrate is False
        def disconnect(self): pass
    mods = {"lerobot": types.ModuleType("lerobot"), "lerobot.utils": types.ModuleType("lerobot.utils"), "lerobot.teleoperators": types.ModuleType("lerobot.teleoperators")}
    const = types.ModuleType("lerobot.utils.constants"); const.HF_LEROBOT_CALIBRATION, const.ROBOTS, const.TELEOPERATORS = tmp_path, "robots", "teleoperators"
    sl = types.ModuleType("lerobot.teleoperators.so_leader"); sl.SO101Leader = FakeLeader; sl.SO101LeaderConfig = lambda **k: k
    mods.update({"lerobot.utils.constants": const, "lerobot.teleoperators.so_leader": sl, "lerobot.robots": None, "lerobot.robots.so_follower": None})   # None: importing the follower raises
    for k, v in mods.items():
        monkeypatch.setitem(sys.modules, k, v)
    T.main(["--leader-port", "x", "--leader-id", "L", "--follower-id", "F_long", "--dry-run", "--seconds", "0.02", "--fps", "500", "--clip-log", str(tmp_path / "c.jsonl")])
    out = capsys.readouterr().out
    assert "offsets" in out and "CLIP shoulder_lift" in out
    assert (tmp_path / "c.jsonl").read_text().strip()


def test_wrapper_refuses_a_follower_id_without_long(capsys):
    with pytest.raises(SystemExit):
        T.main(["--leader-port", "x", "--follower-id", "follower", "--dry-run"])
    assert "does not contain 'long'" in capsys.readouterr().err
    assert T.DEFAULT_FOLLOWER_ID == "so101_long_follower" and T.is_long_id(T.DEFAULT_FOLLOWER_ID)


def test_slow_start_lifts_the_folded_follower_to_the_clipped_leader_pose_in_small_steps():
    """--ramp-start-s: the long arm's ready pose is its folded rest on the spring post (lift -63 deg), below the -17 deg floor. The ramp takes it to the
    leader's clipped command in small steps; afterwards the start check passes (no 46 deg jump on the first teleop frame)."""
    m = T.LongFollowerMap(LEAD, FOL, {}, (-17.0, 75.0))
    ld, fo = B.MockLeader(LEAD), B.MockFollower(FOL, present={"shoulder_pan": 0.0, "shoulder_lift": -60.0, "elbow_flex": 90.0, "wrist_flex": -90.0, "wrist_roll": 10.0, "gripper": 5.0})
    ld.physical.update({"shoulder_lift": -100.0, "elbow_flex": 90.0, "wrist_flex": -90.0})            # the leader folded at rest too
    before = T.start_check(ld, fo, m)["deviation_deg"]
    assert abs(before["shoulder_lift"]) > T.START_TOL_DEG                                               # what refused the touch run
    t = [0.0]
    T.ramp_to_leader(ld, fo, m, 3.0, fps=30.0, echo=lambda s: None, clock=lambda: t[0], sleep=lambda dt: t.__setitem__(0, t[0] + max(dt, 1 / 30)))
    lifts = [a["shoulder_lift.pos"] for a in fo.sent]
    assert len(fo.sent) == 90 and max(abs(b - a) for a, b in zip(lifts, lifts[1:])) < 1.0               # ~0.5 deg per tick, never a jump
    after = T.start_check(ld, fo, m)["deviation_deg"]
    assert all(abs(v) < 1.0 for v in after.values())
    assert fo.physical["shoulder_lift"] == pytest.approx(-17.0, abs=0.2)                                # held at the floor, not lowered to the leader's -100
