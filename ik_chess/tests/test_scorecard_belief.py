"""#170 acceptance: `scorecard.py --noise tilt` runs (it used to write 'unsupported_noise'), the rows record the truth and belief configs in full, and the scorecard's own BeliefWorld wrapper is gone (the core ik_chess.belief one is used).
Run from ik_chess/: python -m pytest tests/test_scorecard_belief.py -q"""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
SC = HERE / "scripts" / "scorecard.py"


def test_the_scorecard_wrapper_is_deleted_and_the_core_one_is_used():
    src = SC.read_text()
    assert "class BeliefWorld" not in src
    assert "from ik_chess.belief import BeliefWorld" in src
    assert "unsupported_noise" not in src.split("def summarize")[0], "tilt noise is no longer refused"


@pytest.mark.parametrize("noise", ["tilt", "pose,tilt"])
def test_tilt_noise_runs_and_records_both_configs(tmp_path, noise):
    env = dict({k: v for k, v in os.environ.items() if not k.startswith("IK_")}, PYTHONPATH="", MUJOCO_GL="osmesa")        # the scorecard refuses to run with any IK_* variable set
    r = subprocess.run([sys.executable, str(SC), "--arm", "long", "--board", "b57", "--set", "fide_c02", "--game", "tour_k", "--seed", "1", "--noise", noise,
                        "--tilt-deg", "3", "--max-plies", "1", "--out", str(tmp_path)], capture_output=True, text=True, env=env, cwd=HERE.parent, timeout=1500)
    assert r.returncode == 0, r.stderr[-1500:]
    rows = [json.loads(x) for x in (tmp_path / "rows.jsonl").read_text().splitlines() if x]
    assert rows and all(x.get("outcome") != "unsupported_noise" for x in rows)
    cfg = next(x["config"] for x in rows if x.get("config"))
    tb = cfg["truth_belief"]
    assert set(tb) == {"truth", "belief", "error"} and len(tb["truth"]["scene_tilt"]) == 9 and len(tb["belief"]["scene_tilt"]) == 9
    assert tb["truth"]["tilt_deg"] == pytest.approx(3.0, abs=1e-3) and tb["belief"]["tilt_deg"] == pytest.approx(0.0, abs=1e-3)
    assert tb["error"]["tilt_deg"] == pytest.approx(-3.0, abs=1e-3)
    assert set(cfg["tilt_truth_deg"]) == {"about_x", "about_y"}
