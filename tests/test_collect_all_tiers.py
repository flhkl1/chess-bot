"""#384: every test file of the fast and slow tiers must collect (an ImportError in a slow-tier file was invisible to every gate for three days). The pure parts are unit-tested here; the
whole check (`python ci/check_collect.py`, about 15 s, no simulation) runs as the last test."""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ci"))
import check_collect as cc  # noqa: E402

OUT = """\
________ ERROR collecting ik_chess/real/tests/test_a.py ________
E   ImportError: cannot import name 'x'
=========================== short test summary info ============================
ERROR ik_chess/real/tests/test_a.py
ERROR tests/test_b.py - SyntaxError: invalid syntax
!!!!!!!!!!!!!!!!!!!! Interrupted: 2 errors during collection !!!!!!!!!!!!!!!!!!!!
"""


def test_the_errors_are_read_from_the_header_and_the_summary_lines():
    assert cc.collection_errors(OUT) == ["ik_chess/real/tests/test_a.py", "tests/test_b.py"]
    assert cc.collection_errors("1095 tests collected in 12.06s") == []


def test_an_unlisted_error_fails_and_a_listed_one_does_not():
    errs = ["ik_chess/real/tests/test_a.py", "tests/test_b.py"]
    assert cc.judge(errs, {"ik_chess/real/tests/test_a.py": "#1"}, set(errs)) == (["tests/test_b.py"], [])
    assert cc.judge(errs, {k: "#1" for k in errs}, set(errs)) == ([], [])


def test_a_listed_file_that_collects_again_is_stale():
    assert cc.judge([], {"tests/test_b.py": "#1"}, {"tests/test_b.py"}) == ([], ["tests/test_b.py"])


def test_the_tier_lists_name_only_existing_files():
    files = cc.tier_files()
    assert files and all((ROOT / f).exists() for f in files), [f for f in files if not (ROOT / f).exists()]


def test_every_test_file_of_the_fast_and_slow_tiers_collects():
    r = subprocess.run([sys.executable, str(ROOT / "ci" / "check_collect.py"), "--python", sys.executable], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-1500:]
