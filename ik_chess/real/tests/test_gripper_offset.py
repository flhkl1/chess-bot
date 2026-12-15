import numpy as np

from real.driver import Units


def test_gripper_offset_shifts_only_the_jaw_and_round_trips():
    """2026-12-03 (long arm): the real jaw read 3.85 deg more open than the model at the same width; the offset applies to the jaw only, both ways."""
    u0, u = Units(gripper_map="percent"), Units(gripper_map="percent", gripper_offset_deg=3.85)
    q = np.array([0.1, -0.2, 0.3, -0.4, 0.5, np.radians(-5.1)])
    a, b = u0.to_lerobot(q), u.to_lerobot(q)
    assert all(abs(a[k] - b[k]) < 1e-9 for k in a if not k.startswith("gripper"))
    assert abs(a["gripper.pos"] - b["gripper.pos"]) > 1e-6
    back = u.from_lerobot(b)
    assert np.allclose(back, q, atol=1e-6)
    assert np.isclose(u0.from_lerobot(b)[5], q[5] + np.radians(3.85), atol=1e-6)
