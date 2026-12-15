"""#599 (#597): the hover gate and the load allowance are opt-in. The long rig's own config does not switch them on, so a real Session replay behaves
as it did before the PR; a replayer without the two attributes and one with them at 0 send the same commands and log no hover_gate."""
import json
from pathlib import Path

import numpy as np

from real.config import Config
from real.tests.test_fastgrasp_597 import _run

ROOT = Path(__file__).resolve().parents[3]
CFG = ROOT / "calib" / "ik_real_long.json"


def test_the_long_rigs_config_leaves_the_hover_gate_and_load_allowance_off():
    setup = Config.load(CFG).setup
    assert int(setup.get("hover_settle_ticks", 0)) == 0
    assert float(setup.get("trim_load_per_deg", 0.0)) == 0.0
    assert "hover_settle_ticks" not in json.loads(CFG.read_text())["setup"] and "trim_load_per_deg" not in json.loads(CFG.read_text())["setup"]


def test_the_default_replay_is_the_old_replay():
    """The Session sets hover_settle_ticks = 0 and trim_load_per_deg = 0.0 when the config has no key (session.py): that equals not setting them."""
    _, d0, r0, k0, e0 = _run(False)
    assert not [e for e in r0.trim_log if e.get("event") == "hover_gate"]
    assert not hasattr(r0, "hover_settle_ticks") and not hasattr(r0, "trim_load_per_deg")
    import real.tests.test_fastgrasp_597 as T
    plan, d1, r1 = None, None, None
    q_s = np.r_[T._q(0.6), T.G_OPEN]
    from real import fastmove as FM
    FM.COLUMN_DPS = 0.0
    plan = T._fast_plan(q_s)
    d1 = T.ClampedServo(plan.traj[0])
    r1 = T.trim_replayer(d1, grasp_trim=True, hold_down_cap=0.05, load_of=lambda q5: np.array([0.0, T.GRAV, 0.0, 0.0, 0.0]))
    r1.trim_keep_close, r1.preclose_settle_ticks, r1.free_hold_window = True, 150, 60
    r1.hover_settle_ticks, r1.trim_load_per_deg = 0, 0.0
    try:
        r1.run(plan)
    except Exception:    # noqa: BLE001
        pass
    assert len(d0.sent) == len(d1.sent) and np.allclose(np.array(d0.sent), np.array(d1.sent))
    assert not [e for e in r1.trim_log if e.get("event") == "hover_gate"]
