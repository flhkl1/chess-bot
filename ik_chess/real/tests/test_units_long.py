"""The calibration hand-off for the LONG follower (runner, 2026-12-03): lerobot-calibrate gives the long follower a shoulder_lift range that ends at the spring post,
so its range MIDPOINT is not the leader's. The real runner (Units / JointBridge) must still map the same raw servo tick to the same model pose, and the powered
-55 deg floor must lie above the post. No hardware, no lerobot."""
import json
from pathlib import Path

import numpy as np
import pytest

from real import paths

pytest.importorskip("arm", reason="Kripner's repo (third_party/vla-chess) not available")
from real.driver import Units  # noqa: E402

TICKS = 4096
MAX_RES = 4095


def _stock():
    d = json.loads(Path(paths.vla_dir() / "arm" / "so101_follower_calib.json").read_text())
    return {k: v for k, v in d.items() if not k.startswith("_")}


def _long(post_deg=-60.0, hi_deg=100.0):
    """A long-follower calibration as lerobot-calibrate writes it: homed at the middle pose (raw 2048), shoulder_lift range_min AT the post, other joints full sweeps."""
    c = {k: dict(v) for k, v in _stock().items()}
    c["shoulder_lift"].update(range_min=int(round(2048 + post_deg * TICKS / 360)), range_max=int(round(2048 + hi_deg * TICKS / 360)))
    return c


def _mid(c, m):
    return 0.5 * (c[m]["range_min"] + c[m]["range_max"])


@pytest.mark.parametrize("lift_deg", [-57.0, -55.0, -20.0, 0.0, 40.0, 75.0])
def test_same_raw_tick_means_the_same_model_pose_when_the_shoulder_range_is_cut_by_the_post(lift_deg):
    """The model pose with lift = X deg (0 = the middle pose, raw 2048) must be commanded as raw 2048 + X deg in ticks, whatever the follower's range midpoint is."""
    ours = _long()
    u = Units(ours, _stock())
    q = np.array([0.0, np.radians(lift_deg), 0.3, -0.2, 0.1, 0.3])
    deg = u.to_lerobot(q)["shoulder_lift.pos"]
    raw = deg * MAX_RES / 360.0 + _mid(ours, "shoulder_lift")
    assert abs(raw - (2048 + lift_deg * TICKS / 360)) < 0.6, (lift_deg, raw)
    back = u.from_lerobot(u.to_lerobot(q))
    assert np.abs(back[:5] - q[:5]).max() < 1e-6


def test_the_post_is_a_hard_limit_below_the_powered_floor():
    """joint_limits_rad() reads the CALIBRATED range: the post (-60 deg) must be below the planner's powered floor (-55 deg) by the margin the checklist relies on."""
    from ik_chess.scene import LIFT_PLAN_LIMIT_LONG
    u = Units(_long(), _stock())
    lo, hi = u.joint_limits_rad()
    assert abs(np.degrees(lo[1]) - (-60.0)) < 0.1
    assert lo[1] < LIFT_PLAN_LIMIT_LONG - np.radians(4.0)
    assert hi[1] > np.radians(75.0)


def _patch_calibration(monkeypatch, tmp_path):
    import sys
    import types
    cal = tmp_path / "so101_long_follower.json"
    cal.write_text(json.dumps(_long()))
    fake = types.ModuleType("robots")
    fake.lerobot_calibration_file = lambda robot_id, kind="robots/so_follower": cal
    monkeypatch.setitem(sys.modules, "robots", fake)


def test_a_long_robot_id_with_the_stock_rigs_default_residual_fails_loudly(monkeypatch, tmp_path):
    """#407: Config.joint_residual defaults to calib/joint_residual_deg.json, the STOCK rig's fit; a long follower must name its own file."""
    from real.config import Config
    _patch_calibration(monkeypatch, tmp_path)
    with pytest.raises(ValueError, match="stock rig"):
        Units.from_config(Config(arm="ext:140,150", robot_id="so101_long_follower"))


def test_a_long_robot_id_with_its_own_residual_file_loads_it(monkeypatch, tmp_path):
    from real.config import Config
    _patch_calibration(monkeypatch, tmp_path)
    own = tmp_path / "long_residual.json"
    own.write_text(json.dumps({"shoulder_lift": 1.0, "elbow_flex": 0.0, "wrist_flex": 0.0}))
    u = Units.from_config(Config(arm="ext:140,150", robot_id="so101_long_follower", joint_residual=str(own)))
    assert abs(u.bridge.residual[1] - 1.0) < 1e-9
    with pytest.raises(FileNotFoundError):
        Units.from_config(Config(arm="ext:140,150", robot_id="so101_long_follower", joint_residual=str(tmp_path / "typo.json")))


def test_a_stock_robot_id_keeps_the_default_residual_behaviour(monkeypatch, tmp_path):
    from real.config import Config
    _patch_calibration(monkeypatch, tmp_path)
    Units.from_config(Config(arm="stock", robot_id="New"))      # no ValueError: the stock rig's own file is its residual
