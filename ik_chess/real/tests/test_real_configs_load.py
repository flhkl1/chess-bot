"""Every tracked real-arm config must load in the runner as this branch is (PR #610): Config.load accepts its keys and the board layout builds from its
board model and setup. Merging the Dec 10 rig into main found all 16 long-arm configs refused ("unknown config keys ['clock']": main had removed the
clock, the rig's configs still set it off), and no test loaded them. CI checks out calib/ and night_1208/run_logs/configs/ (.github/workflows/tests.yml)."""
import subprocess
from pathlib import Path

import pytest

from real import boardlayout as BL
from real.config import Config

ROOT = Path(__file__).resolve().parents[3]


def _configs():
    out = subprocess.run(["git", "-C", str(ROOT), "ls-files", "calib/*.json", "night_1208/run_logs/configs/*.json"],
                         capture_output=True, text=True).stdout.split()
    return [p for p in out if (ROOT / p).is_file() and '"board_model"' in (ROOT / p).read_text()]


CONFIGS = _configs()


def test_the_rig_configs_are_checked_out_and_found():
    for p in ("calib/ik_real_long.json", "night_1208/run_logs/configs/ik_real_long.game.json"):
        assert p in CONFIGS, (p, CONFIGS)


@pytest.mark.parametrize("path", CONFIGS)
def test_the_config_loads_and_builds_its_board_layout(path, monkeypatch):
    monkeypatch.chdir(ROOT)
    cfg = Config.load(ROOT / path)
    BL.layout_from_board_model(BL.load_model(cfg.board_model), cfg.robot_color, cfg.setup or {}, arm=cfg.arm)
