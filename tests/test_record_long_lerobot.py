"""record_long.py against the REAL LeRobotDataset (state only, no cameras, no hardware): the stored `action` column is the corrected command, the sidecar exists.
Imports lerobot (heavy): run through dibs, e.g. dibs submit --cpus 2 --mem 3G --time 5m -- python -m pytest tests/test_record_long_lerobot.py"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("lerobot")
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot" / "arms" / "leader_stock")]
import mock_bus as B  # noqa: E402
import record_long as R  # noqa: E402
import teleop_long as T  # noqa: E402

LEAD, FOL = B.stock_calibration(), B.long_follower_calibration(-60.0)


class FakeRobot(B.MockFollower):
    name = "so101_follower"
    cameras = {}
    action_features = {f"{m}.pos": float for m in B.MOTORS}
    observation_features = {f"{m}.pos": float for m in B.MOTORS}


def test_real_dataset_round_trip(tmp_path):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    fo = FakeRobot(FOL)
    ld = B.MockLeader(LEAD)
    ld.physical.update({"shoulder_lift": -75.0, "shoulder_pan": 10.0, "gripper": 40.0})
    mapper = T.LongFollowerMap(LEAD, FOL)
    root = tmp_path / "ds"
    ds = LeRobotDataset.create("local/test_long", 30, root=root, robot_type=fo.name, features=R.lerobot_features(fo), use_videos=False)
    saved = R.run_session(ld, fo, mapper, ds, R.lerobot_make_frame(ds), "Move the king from e2 to b3", 2, 200, 0.05, 0.0, T.ClipLog(None, lambda *_: None), root, dict(follower_id="so101_long_follower"),
                          echo=lambda *_: None, sleep=lambda s: None, check_start=False)
    ds.finalize()
    assert saved == [0, 1]
    back = LeRobotDataset("local/test_long", root=root)
    assert back.num_episodes == 2
    row = back.hf_dataset[0]
    act = np.array(row["action"], dtype=float)
    sent = fo.sent[0]
    assert act[1] == pytest.approx(sent["shoulder_lift.pos"], abs=1e-3) and act[0] == pytest.approx(sent["shoulder_pan.pos"], abs=1e-3)
    meta = json.loads((root / "meta" / R.META_NAME).read_text())
    assert meta["episodes"]["1"]["clip_frames_per_joint"]["shoulder_lift"] == meta["episodes"]["1"]["frames"]
