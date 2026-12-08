"""Slow tier workflow tooling (#563): the matrix comes from ci/test_tiers.txt, the summary and compare are pure."""
import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("slow_tier", ROOT / "ci" / "slow_tier.py")
st = importlib.util.module_from_spec(spec)
sys.modules["slow_tier"] = st
spec.loader.exec_module(st)

TIERS = "# header\na/test_x.py slow  # c\nb/test_y.py hardware\nik_chess/tests/test_matrix_smoke.py slow\nik_chess/tests/test_determinism.py slow\nc/test_z.py slow\n"


def test_plan_takes_slow_only_and_skips_heavy_yml_files():
    rows = st.plan(TIERS, {"a/test_x.py": {"est": "30m"}})
    assert [r["file"] for r in rows] == ["a/test_x.py", "c/test_z.py"]
    assert rows[0]["name"] == "a__test_x" and rows[0]["timeout"] == 135 and rows[1]["timeout"] == 55


def test_timeout_is_clamped():
    assert st.job_timeout("1m") == st.MIN_TIMEOUT and st.job_timeout("5h") == st.MAX_TIMEOUT


def test_real_matrix_covers_every_slow_file():
    tiers = (ROOT / "ci" / "test_tiers.txt").read_text()
    rows = st.plan(tiers, st.budget())
    assert {r["file"] for r in rows} | set(st.RUN_BY_HEAVY) == set(st.slow_files(tiers))
    assert len({r["name"] for r in rows}) == len(rows) <= 256


def _res(**tests):
    return {"files": {"f.py": {"status": "fail" if "fail" in tests.values() else "pass", "tests": tests}}}


def test_compare_reports_new_and_fixed():
    out = st.compare(_res(a="pass", b="fail"), _res(a="fail", b="pass"))
    assert any(l.startswith("NEW") and " a " in l for l in out) and any(l.startswith("FIXED") and " b " in l for l in out)
    assert st.compare(_res(a="pass"), _res(a="pass")) == ["no differences"]


def test_file_status_timeout_and_crash():
    assert st.file_status({"rc": 124, "junit": True, "tests": {}}) == "timeout"
    assert st.file_status({"rc": 1, "junit": False, "tests": {}}) == "crashed"
    assert st.file_status({"rc": 0, "junit": True, "tests": {"a": "pass"}}) == "pass"
    assert st.file_status({"rc": 1, "junit": True, "tests": {"a": "error"}}) == "error"
