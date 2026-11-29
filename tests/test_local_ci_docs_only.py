"""local/fast-tier skips a commit that changes only docs or data (#167): `docs/**` text and images, any `*.md`, `.beads/**`. Anything else, an empty diff, or a code file hiding under docs/ runs the full gate.
Pure Python (the tool is imported, nothing is run)."""
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("local_fast_tier", ROOT / "tools" / "ci" / "local_fast_tier.py")
LF = importlib.util.module_from_spec(spec)
spec.loader.exec_module(LF)


def test_a_pure_docs_and_data_diff_skips():
    assert LF.docs_only(["docs/PLAN.md", "docs/img/arm.png", "README.md", "ik_chess/README.md", ".beads/issues.jsonl", "docs/sub/photo.JPG"])


def test_a_code_file_anywhere_means_no_skip():
    assert not LF.docs_only(["docs/PLAN.md", "ik_chess/ik_chess/motion.py"])
    assert not LF.docs_only(["ci/fast_tests.txt"])
    assert not LF.docs_only(["tools/ci/local_fast_tier.py", "README.md"])
    assert not LF.docs_only([".github/workflows/tests.yml"])


def test_a_python_or_script_file_under_docs_means_no_skip():
    assert not LF.docs_only(["docs/make_figures.py"])
    assert not LF.docs_only(["docs/run.sh", "docs/NOTES.md"])
    assert not LF.docs_only(["docs/conf.json"])


def test_an_empty_diff_means_no_skip():
    assert not LF.docs_only([])
    assert not LF.docs_only([""])


def test_shard_mem_file_matches_the_measured_peaks():
    import json
    m = json.loads((ROOT / "ci" / "shard_mem.json").read_text())
    assert m["default"] == "3G" and m["4"] == "3.2G", m


def test_the_gate_checkout_contains_the_files_the_fast_tier_needs():
    """tests/test_act_grasp.py reads docs/act_teleop/episode_schedule.csv; the gate's sparse checkout did not include docs/, so the gate would have failed on a clean checkout (it only passed where the file happened to exist)."""
    assert "/docs/act_teleop/" in LF.SPARSE, LF.SPARSE
