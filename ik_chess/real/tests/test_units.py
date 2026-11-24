import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import mujoco
import numpy as np
import pytest

from real import paths
from real.paths import ROOT

pytest.importorskip("arm", reason="Kripner's repo (third_party/vla-chess) not available")
from real.driver import Units  # noqa: E402

ARMS = ROOT / "src" / "robot" / "arms"
JN = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def test_extended_arm_has_the_same_joint_convention_as_stock():
    """Kripner's mapping (zero = range midpoint, ranges) is only valid if the extended MJCF keeps axes, ranges and the zero pose."""
    st = mujoco.MjModel.from_xml_path(str(ARMS / "so101_stock.xml"))
    ex = mujoco.MjModel.from_xml_path(str(ARMS / "so101_extended.xml"))
    for j in JN:
        a, b = st.joint(j), ex.joint(j)
        assert np.allclose(a.range, b.range, atol=1e-6), (j, a.range, b.range)
        assert np.allclose(a.axis, b.axis, atol=1e-9), j


def test_units_round_trip_all_six_joints_including_jaw_extremes():
    u = Units(None, None)
    rng = np.random.default_rng(0)
    for g in (-0.17, 0.0, 0.3, 0.8, 1.2, 1.7):
        q = np.append(rng.uniform(-1.2, 1.2, 5), g)
        back = u.from_lerobot(u.to_lerobot(q))
        assert np.abs(back[:5] - q[:5]).max() < 1e-6
        assert abs(back[5] - q[5]) < 0.02, (g, back[5])


def test_units_bridge_between_different_calibrations_is_identity_on_the_wire():
    import json
    ours = json.loads(Path(paths.vla_dir() / "arm" / "so101_follower_calib.json").read_text())
    shifted = {k: dict(v) for k, v in ours.items() if not k.startswith("_")}
    for m in ("shoulder_pan", "elbow_flex"):
        shifted[m]["range_min"] += 40
        shifted[m]["range_max"] += 40
    u = Units({k: v for k, v in shifted.items()}, {k: v for k, v in ours.items() if not k.startswith("_")})
    q = np.array([0.2, -0.4, 0.9, 0.5, 0.1, 0.4])
    assert np.abs(u.from_lerobot(u.to_lerobot(q)) - q)[:5].max() < 1e-6
    lo, hi = u.joint_limits_rad()
    assert (lo < hi).all()
