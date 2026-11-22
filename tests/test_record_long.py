"""record_long.py and the record_demos.py routing, on the mocked bus (no hardware, no lerobot import): the recorded `action` is the corrected command that was sent to
the long follower; clip events go to meta/teleop_long.json; same staging as teleop_long.py."""
import importlib.util
import json
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot" / "arms" / "leader_stock")]
import mock_bus as B  # noqa: E402
import record_long as R  # noqa: E402
import teleop_long as T  # noqa: E402

LEAD, FOL = B.stock_calibration(), B.long_follower_calibration(-60.0)


class FakeDataset:
    def __init__(self):
        self.frames, self.saved, self.cleared, self.num_episodes = [], [], 0, 0

    def add_frame(self, f): self.frames.append(f)
    def clear_episode_buffer(self): self.cleared += 1; self.frames = []
    def save_episode(self): self.saved.append(list(self.frames)); self.frames = []; self.num_episodes += 1


def make_frame(obs, action, task):
    return {"observation.state": dict(obs), "action": dict(action), "task": task}


def kit(lift=0.0, follower_cls=B.MockFollower):
    ld, fo = B.MockLeader(LEAD), follower_cls(FOL)
    ld.physical["shoulder_lift"] = lift
    return ld, fo, T.LongFollowerMap(LEAD, FOL)


def test_recorded_action_is_the_corrected_command_and_replays_the_leaders_pose():
    ld, fo, m = kit(20.0)
    ld.physical.update({"shoulder_pan": 15.0, "elbow_flex": -25.0, "wrist_flex": 35.0})
    ds = FakeDataset()
    info = R.record_episode(ld, fo, m, ds, make_frame, "Move the king from e2 to b3", 1000, 0.02, sleep=lambda s: None, check_start=False)
    assert ds.frames and info["frames"] == len(ds.frames)
    raw = ld.get_action()
    rec = ds.frames[-1]["action"]
    assert abs(rec["shoulder_lift.pos"] - raw["shoulder_lift.pos"]) > 20            # NOT the raw leader reading stock lerobot-record would store
    assert rec == fo.sent[-1]                                                      # the command actually sent
    replay = B.MockFollower(FOL)
    replay.send_action(rec)                                                        # replaying the recorded action on the long follower reproduces the leader's pose
    for j, v in (("shoulder_lift", 20.0), ("shoulder_pan", 15.0), ("elbow_flex", -25.0), ("wrist_flex", 35.0)):
        assert replay.physical[j] == pytest.approx(v, abs=0.2)
    assert "shoulder_lift.pos" in ds.frames[0]["observation.state"]      # the follower's own state is recorded as usual
    assert ds.frames[0]["task"] == "Move the king from e2 to b3"


def test_the_action_returned_by_send_action_is_what_gets_recorded():
    class Capping(B.MockFollower):
        def send_action(self, action):
            capped = dict(action); capped["elbow_flex.pos"] = 1.234          # like LeRobot's max_relative_target
            super().send_action(capped); return capped
    ld, fo, m = kit(0.0, Capping)
    ds = FakeDataset()
    R.record_episode(ld, fo, m, ds, make_frame, "t", 1000, 0.01, sleep=lambda s: None)
    assert all(f["action"]["elbow_flex.pos"] == 1.234 for f in ds.frames)


def test_clip_events_in_the_episode_metadata(tmp_path):
    ld, fo, m = kit(-75.0)                                                          # the leader's shoulder is pulled back past -55 deg
    ds = FakeDataset()
    lines = []
    saved = R.run_session(ld, fo, m, ds, make_frame, "t", 2, 1000, 0.01, 0.0, T.ClipLog(None, lines.append), tmp_path, dict(follower_id="so101_long_follower"), echo=lines.append, sleep=lambda s: None, check_start=False)
    assert saved == [0, 1] and len(ds.saved) == 2
    meta = json.loads((tmp_path / "meta" / R.META_NAME).read_text())
    assert meta["follower_id"] == "so101_long_follower" and set(meta["episodes"]) == {"0", "1"}
    e = meta["episodes"]["0"]
    assert e["clip_frames_per_joint"]["shoulder_lift"] == e["frames"] and e["clip_events"][0]["joint"] == "shoulder_lift"
    assert e["clip_events"][0]["sent_deg"] > e["clip_events"][0]["requested_deg"] and "soft limit" in e["clip_events"][0]["reason"]
    assert e["offsets_deg"]["shoulder_lift"] == pytest.approx(-21.45, abs=0.1) and e["lift_model_limits_deg"] == [-55.0, 100.0]
    assert any("[clip]" in l for l in lines)


def test_no_clips_gives_empty_events(tmp_path):
    ld, fo, m = kit(10.0)
    ds = FakeDataset()
    R.run_session(ld, fo, m, ds, make_frame, "t", 1, 1000, 0.01, 0.0, T.ClipLog(None, lambda *_: None), tmp_path, {}, echo=lambda *_: None, sleep=lambda s: None)
    e = json.loads((tmp_path / "meta" / R.META_NAME).read_text())["episodes"]["0"]
    assert e["clip_frames_per_joint"] == {} and e["clip_events"] == []


def test_ctrl_c_discards_the_episode_in_progress(tmp_path):
    ld, fo, m = kit(0.0)
    calls = {"n": 0}
    orig = ld.get_action
    def boom():
        calls["n"] += 1
        if calls["n"] > 3: raise KeyboardInterrupt
        return orig()
    ld.get_action = boom
    ds = FakeDataset()
    saved = R.run_session(ld, fo, m, ds, make_frame, "t", 3, 1000, 5.0, 0.0, T.ClipLog(None, lambda *_: None), tmp_path, {}, echo=lambda *_: None, sleep=lambda s: None)
    assert saved == [] and ds.cleared == 1 and ds.saved == [] and not (tmp_path / "meta" / R.META_NAME).exists()


def test_recording_refuses_to_start_when_the_arms_disagree():
    ld, fo, m = kit(0.0)
    fo.physical["elbow_flex"] = 70.0
    with pytest.raises(RuntimeError, match="refusing to start"):
        R.record_episode(ld, fo, m, FakeDataset(), make_frame, "t", 1000, 0.01, sleep=lambda s: None)
    assert fo.sent == []


def test_reset_period_follows_the_leader_without_recording(tmp_path):
    ld, fo, m = kit(5.0)
    ds = FakeDataset()
    R.drive(ld, fo, m, 0.01, 1000, T.ClipLog(None, lambda *_: None), sleep=lambda s: None)
    assert fo.sent and ds.frames == []


def fake_lerobot(monkeypatch, tmp_path, follower=None, lift=-70.0):
    (tmp_path / "teleoperators" / "so_leader").mkdir(parents=True); (tmp_path / "robots" / "so_follower").mkdir(parents=True)
    (tmp_path / "teleoperators" / "so_leader" / "leader.json").write_text(json.dumps(LEAD))
    (tmp_path / "robots" / "so_follower" / "so101_long_follower.json").write_text(json.dumps(FOL))

    class FakeLeader(B.MockLeader):
        is_calibrated = True
        def __init__(self, cfg): super().__init__(LEAD); self.physical["shoulder_lift"] = lift
        def connect(self, calibrate=True): assert calibrate is False
        def disconnect(self): pass
    mods = {"lerobot": types.ModuleType("lerobot"), "lerobot.utils": types.ModuleType("lerobot.utils"), "lerobot.teleoperators": types.ModuleType("lerobot.teleoperators"),
            "lerobot.datasets": None, "lerobot.datasets.lerobot_dataset": None}
    const = types.ModuleType("lerobot.utils.constants"); const.HF_LEROBOT_CALIBRATION, const.ROBOTS, const.TELEOPERATORS, const.HF_LEROBOT_HOME = tmp_path, "robots", "teleoperators", tmp_path
    sl = types.ModuleType("lerobot.teleoperators.so_leader"); sl.SO101Leader = FakeLeader; sl.SO101LeaderConfig = lambda **k: k
    mods.update({"lerobot.utils.constants": const, "lerobot.teleoperators.so_leader": sl})
    if follower is None:
        mods.update({"lerobot.robots": None, "lerobot.robots.so_follower": None})          # importing the follower raises: dry-run must never touch it
    else:
        mods.update({"lerobot.robots": types.ModuleType("lerobot.robots"), "lerobot.robots.so_follower": follower})
    for k, v in mods.items():
        monkeypatch.setitem(sys.modules, k, v)


def test_cli_dry_run_records_nothing_and_never_touches_follower_or_dataset(tmp_path, monkeypatch, capsys):
    fake_lerobot(monkeypatch, tmp_path)
    R.main(["--leader-port", "x", "--dry-run", "--seconds", "0.02", "--fps", "500", "--clip-log", str(tmp_path / "c.jsonl")])
    out = capsys.readouterr().out
    assert "CLIP shoulder_lift" in out and "nothing was recorded" in out
    assert not (tmp_path / "meta").exists()


def test_cli_check_only_is_read_only(tmp_path, monkeypatch, capsys):
    class FF(B.MockFollower):
        is_calibrated = True
        def __init__(self, cfg): super().__init__(FOL)
        def connect(self, calibrate=True): assert calibrate is False
        def disconnect(self): pass
    fm = types.ModuleType("lerobot.robots.so_follower"); fm.SO101Follower = FF; fm.SOFollowerRobotConfig = lambda **k: k
    fake_lerobot(monkeypatch, tmp_path, follower=fm, lift=0.0)
    created = []
    monkeypatch.setattr(FF, "send_action", lambda self, a: created.append(a), raising=False)
    R.main(["--leader-port", "x", "--follower-port", "y", "--check-only", "--i-am-at-the-robot"])
    out = capsys.readouterr().out
    assert "follower - command" in out and created == []


def test_cli_live_needs_flag_dataset_and_a_long_id(tmp_path, monkeypatch, capsys):
    fake_lerobot(monkeypatch, tmp_path)
    with pytest.raises(SystemExit):
        R.main(["--leader-port", "x", "--follower-port", "y", "--dataset-repo-id", "local/a", "--task", "t"])
    assert "--i-am-at-the-robot" in capsys.readouterr().err
    with pytest.raises(SystemExit):
        R.main(["--leader-port", "x", "--follower-id", "follower", "--dry-run"])
    assert "does not contain 'long'" in capsys.readouterr().err


def load_record_demos():
    spec = importlib.util.spec_from_file_location("record_demos", ROOT / "src" / "policy" / "record_demos.py")
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


def args(**k):
    d = dict(follower_id="so101_long_follower", leader_id="leader", follower_port="/dev/ttyACM0", leader_port="/dev/ttyACM1", overhead="0", wrist="2", dataset="local/x", seconds=20.0,
             dry_run=False, check_only=False, i_am_at_the_robot=False)
    d.update(k)
    return types.SimpleNamespace(**d)


def test_record_demos_refuses_the_long_arm_without_a_stage_flag():
    rd = load_record_demos()
    with pytest.raises(SystemExit) as e:
        rd.long_command(args())
    assert "record_long.py" in str(e.value) and "--dry-run" in str(e.value)


def test_record_demos_routes_the_long_arm_through_record_long(monkeypatch):
    rd = load_record_demos()
    ran = []
    monkeypatch.setattr(rd.subprocess, "run", lambda cmd, check: ran.append(cmd))
    rd.record_one(args(i_am_at_the_robot=True), "Move the king from e2 to b3", resume=True)
    cmd = ran[0]
    assert cmd[1].endswith("leader_stock/record_long.py") and "lerobot-record" not in cmd
    assert "--i-am-at-the-robot" in cmd and "--resume" in cmd and cmd[cmd.index("--task") + 1] == "Move the king from e2 to b3" and cmd[cmd.index("--follower-id") + 1] == "so101_long_follower"
    rd.record_one(args(dry_run=True), "t", resume=False)
    assert "--dry-run" in ran[1] and "--i-am-at-the-robot" not in ran[1]


def test_record_demos_keeps_lerobot_record_for_a_stock_follower(monkeypatch):
    rd = load_record_demos()
    ran = []
    monkeypatch.setattr(rd.subprocess, "run", lambda cmd, check: ran.append(cmd))
    rd.record_one(args(follower_id="follower"), "Move the king from e2 to b3", resume=False)
    assert ran[0][0] == "lerobot-record" and "--robot.id=follower" in ran[0]
    assert rd.is_long("so101_long_follower") and rd.is_long("LongArm") and not rd.is_long("follower")
