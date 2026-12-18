"""The real-arm launchers keep the arm's settings from the Dec 10 games (PR #610). scripts/long_arm/real_arm_defaults.sh pins main's newer simulator defaults, which never ran on the arm,
to the values the Dec 10 games planned with, and both launchers source it before they start Python. A value the caller sets wins (IK_REAL_SERVO=1 cl.sh ... tries main's).
With these values the merged twin replays both Dec 10 games identically (every log line, camera look and per-move record). CI checks out scripts/long_arm/ (.github/workflows/tests.yml)."""
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DEFAULTS = ROOT / "scripts" / "long_arm" / "real_arm_defaults.sh"
from real.dec10_settings import DEC10_ENV as DEC10, dec10_env  # noqa: E402  (one copy of the Dec 10 settings)


def _env_after_sourcing(extra=None):
    env = {k: v for k, v in os.environ.items() if k not in DEC10}
    env.update(extra or {})
    out = subprocess.run(["bash", "-c", f'. "{DEFAULTS}" && env'], env=env, capture_output=True, text=True, check=True).stdout
    return dict(line.split("=", 1) for line in out.splitlines() if "=" in line)


def test_the_file_pins_the_values_the_dec10_games_planned_with():
    env = _env_after_sourcing()
    assert {k: env.get(k) for k in DEC10} == DEC10


def test_a_value_the_caller_sets_wins():
    assert _env_after_sourcing({"IK_REAL_SERVO": "1", "IK_WRIST_CONTACTS": "1"})["IK_REAL_SERVO"] == "1"


def test_both_launchers_source_it_before_they_start_python():
    for rel in ("src/closed_loop/rig/cl.sh", "scripts/long_arm/ik.sh"):
        lines = (ROOT / rel).read_text().splitlines()
        src = [i for i, line in enumerate(lines) if line.lstrip().startswith(".") and "real_arm_defaults.sh" in line]
        py = [i for i, line in enumerate(lines) if "python" in line and not line.lstrip().startswith("#")]
        assert src and py and src[0] < py[0], (rel, src, py)


def test_dec10_env_sets_every_setting_then_restores_everything(monkeypatch):
    """The fixture the rig-branch tests use (#615): inside it the planner sees exactly the launcher's values, also the three ik_chess.motion reads at import; afterwards nothing is left changed."""
    from ik_chess import motion as M
    monkeypatch.setenv("IK_REAL_SERVO", "1")
    monkeypatch.delenv("IK_SPRING", raising=False)
    before = (dict(os.environ), M.HOLD_GAP_TYPES, M.RELEASE_RATE, M.UNLOAD_BEFORE_RELEASE)
    with dec10_env():
        assert {k: os.environ.get(k) for k in DEC10} == DEC10
        assert (M.HOLD_GAP_TYPES, M.RELEASE_RATE, M.UNLOAD_BEFORE_RELEASE) == (("knight",), 1.5, False)
    assert (dict(os.environ), M.HOLD_GAP_TYPES, M.RELEASE_RATE, M.UNLOAD_BEFORE_RELEASE) == before
