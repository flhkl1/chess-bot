"""src/robot/analysis/after_session.py on MADE-UP inputs in a temp copy of the files it edits (never the repo's data): the one-command updates for the #400 session."""
import json
import shutil
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src" / "robot" / "analysis"))
import after_session as AS  # noqa: E402

FILES = ["src/robot/arms/spring_measured.json", "hardware/so101_extended_print/masses_pla.json"] + [f"results/structural/antitip_clamp_margins_spm{s}.json" for s in ("", "_riser40", "_riser60")]


@pytest.fixture()
def root(tmp_path):
    for f in FILES:
        (tmp_path / f).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(REPO / f, tmp_path / f)
    return tmp_path


def test_pin_dry_run_changes_nothing_and_apply_updates_lp(root):
    p = root / FILES[0]
    before = p.read_text()
    out = AS.main(["--root", str(root), "pin", "--hook-offset", "3.4", "--upright", "87.5", "--rest", "54.0"])
    assert p.read_text() == before and "74.4" in out[0]
    out = AS.main(["--root", str(root), "pin", "--hook-offset", "3.4", "--apply"])
    S = json.loads(p.read_text())
    assert S["pull_start_pin_centre_mm"] == pytest.approx(74.4) and S["hook_to_pin_centre_mm"] == 3.4
    assert S["pull_start_pin_centre_mm"] == pytest.approx(S["empty_length_mm"] - 2 * S["wire_mm"] + 2 * S["hook_to_pin_centre_mm"])
    assert any("pytest" in l for l in out)


def test_pin_flags_wrong_anchor_geometry(root):
    out = AS.main(["--root", str(root), "pin", "--hook-offset", "3.1", "--upright", "92.0"])
    assert any("anchors are not where the model has them" in l for l in out)


def test_camera_apply_sets_measured_g(root):
    p = root / FILES[1]
    AS.main(["--root", str(root), "camera", "--grams", "41"])
    assert json.loads(p.read_text())["wrist_camera"]["measured_g"] is None
    AS.main(["--root", str(root), "camera", "--grams", "41", "--apply"])
    assert json.loads(p.read_text())["wrist_camera"]["measured_g"] == 41.0


def test_clamp_rescales_stored_rows_exactly(root):
    out = AS.main(["--root", str(root), "clamp", "--kgf", "86"])
    env0 = next(r for r in json.loads((root / FILES[2]).read_text())["rows"] if "blocked TCP" in r["case"] and "envelope" in r["case"])
    import re
    sf = float(re.search(r"envelope blocked-TCP SF ([0-9.]+)", out[1]).group(1))
    assert sf == pytest.approx(env0["sf_tip_at_86kgf"], abs=0.011)     # the stored 86 kgf column is reproduced by the scaling (stored values are rounded to 0.01)
    assert "PASS" in out[-1]
    assert "FAIL" in AS.main(["--root", str(root), "clamp", "--kgf", "30"])[-1]
    assert "LIMITED" in AS.main(["--root", str(root), "clamp", "--kgf", "60", "--share", "0.71"])[-1]


def test_joint_comment_text():
    out = AS.main(["joint", "--joint", "elbow_flex", "--play-mm", "5", "--radius-mm", "500"])
    assert "0.57 deg" in out[0] and "elbow_flex" in out[0]


def test_pin_slack_point_gives_lp_directly_and_checks_the_angle(root):
    p = root / FILES[0]
    out = AS.main(["--root", str(root), "pin", "--slack-mm", "62.6", "--slack-lift-deg", "-25.7"])
    assert "Lp = 62.60 mm" in out[0] and "H = -2.50" in out[2]
    assert any("consistent" in l and "NOT" not in l for l in out)           # sim pin distance at -25.7 deg is about 62.6 mm
    assert any("WARNING" in l for l in out)                                 # force at the +100 deg stop would exceed 40 N with that Lp
    out = AS.main(["--root", str(root), "pin", "--slack-mm", "62.6", "--slack-lift-deg", "-10"])
    assert any("NOT consistent" in l for l in out)
    AS.main(["--root", str(root), "pin", "--slack-mm", "62.6", "--apply"])
    S = json.loads(p.read_text())
    assert S["pull_start_pin_centre_mm"] == 62.6 and S["hook_to_pin_centre_mm"] == pytest.approx(-2.5)
    assert S["pull_start_pin_centre_mm"] == pytest.approx(S["empty_length_mm"] - 2 * S["wire_mm"] + 2 * S["hook_to_pin_centre_mm"])


def test_sim_pin_distance_formula_matches_the_sim_values():
    assert AS._sim_len_mm(0) == pytest.approx(86.88, abs=0.05) and AS._sim_len_mm(-52) == pytest.approx(54.47, abs=0.05)
    assert AS._sim_len_mm(100) == pytest.approx(173.34, abs=0.1) and AS._sim_len_mm(75) == pytest.approx(159.55, abs=0.1)
