"""2026-12-05 (user: no chess clocks): a default run never presses a clock. Config.clock defaults to False (Twin plans with `clock and cfg.clock`), and the long arm's config and the example config say so too. Pure, no simulator."""
import json
from pathlib import Path

from real.config import Config

REAL = Path(__file__).resolve().parents[1]
CALIB = REAL.parents[1] / "calib"


def test_the_default_config_does_not_press_a_clock():
    assert Config().clock is False


def test_the_long_arm_config_does_not_press_a_clock():
    assert Config.load(str(CALIB / "ik_real_long.json")).clock is False


def test_the_example_config_does_not_press_a_clock():
    assert json.loads((REAL / "ik_real.example.json").read_text())["clock"] is False
