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


def _files(rows):
    return [f["file"] for r in rows for f in r["files"]]


def test_plan_takes_slow_only_and_skips_heavy_yml_files():
    rows = st.plan(TIERS, {"a/test_x.py": {"est": "30m"}}, shards=2)
    assert sorted(_files(rows)) == ["a/test_x.py", "c/test_z.py"]
    assert rows[0]["files"][0]["file"] == "a/test_x.py"  # the long file is alone in the heaviest shard
    assert rows[0]["files"][0]["name"] == "a__test_x" and rows[0]["files"][0]["timeout_s"] == 3 * 3 * 30 * 60


def test_pack_balances_by_seconds():
    bins = st.pack([("a", 100), ("b", 60), ("c", 50), ("d", 40), ("e", 10)], 2)
    assert sorted(sum(x) for x in ([{"a": 100, "b": 60, "c": 50, "d": 40, "e": 10}[n] for n in b] for b in bins)) == [120, 140]
    assert len(st.pack([("a", 1)], 12)) == 1


def test_measured_durations_override_estimates():
    rows = st.plan(TIERS, {"a/test_x.py": {"est": "30m"}}, dur={"a/test_x.py": 60, "c/test_z.py": 600}, shards=2)
    assert rows[0]["files"][0]["file"] == "c/test_z.py"


def test_real_matrix_covers_every_slow_file_in_at_most_12_shards():
    tiers = (ROOT / "ci" / "test_tiers.txt").read_text()
    rows = st.plan(tiers, st.budget(), dur=st.durations())
    assert len(rows) <= 12
    fl = _files(rows)
    assert set(fl) | set(st.RUN_BY_HEAVY) == set(st.slow_files(tiers)) and len(fl) == len(set(fl))


def test_run_shard_records_per_file_results_and_summary(tmp_path):
    ok, bad, late = tmp_path / "test_ok.py", tmp_path / "test_bad.py", tmp_path / "test_late.py"
    late.write_text("def test_c():\n    pass\n")
    ok.write_text("def test_a():\n    assert True\n")
    bad.write_text("def test_b():\n    assert 1 == 2\n")
    files = [{"file": str(ok), "name": "ok", "timeout_s": 120}, {"file": str(bad), "name": "bad", "timeout_s": 120}, {"file": str(late), "name": "late", "timeout_s": 120}]
    out = tmp_path / "art" / "slow-shard00"
    assert st.run_shard(files[:2], out, 600, extra=()) == 0
    assert st.run_shard(files[2:], tmp_path / "art" / "slow-shard01", 10, extra=()) == 0  # deadline too short: not run
    st.summarize(str(tmp_path / "art"), str(tmp_path / "sum"))
    res = __import__("json").load(open(tmp_path / "sum" / "results.json"))["files"]
    assert res[str(ok)]["status"] == "pass" and res[str(late)]["status"] == "notrun" and res[str(bad)]["status"] == "fail"
    assert "assert 1 == 2" in (tmp_path / "sum" / "summary.md").read_text()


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


def test_split_file_becomes_parts_that_fit_shards_and_merge_back():
    spl = {"a/test_x.py": st.make_split("a/test_x.py", [f"a/test_x.py::t{i}" for i in range(6)], 3, {f"a/test_x.py::t{i}": 10 * (i + 1) for i in range(6)})}
    assert sorted(len(g["nodes"]) for g in spl["a/test_x.py"]) == [2, 2, 2] and {g["weight"] for g in spl["a/test_x.py"]} == {70.0}
    rows = st.plan(TIERS, {}, dur={"a/test_x.py": 3 * 3600, "c/test_z.py": 60}, shards=3, spl=spl)
    parts = [f for r in rows for f in r["files"] if f["file"] == "a/test_x.py"]
    assert len(parts) == 3 and all(len(p["nodes"]) == 2 for p in parts) and len({p["name"] for p in parts}) == 3
    assert max(r["expected_min"] for r in rows) <= 61  # each part expects 1 h
    a = {"rc": 0, "wall": 5, "junit": True, "tests": {"x::a": "pass"}, "times": {}, "first_error": {}}
    b = {"rc": 1, "wall": 7, "junit": True, "tests": {"x::b": "fail"}, "times": {}, "first_error": {"x::b": "e"}}
    m = st.merge_parts(a, b)
    assert m["wall"] == 12 and set(m["tests"]) == {"x::a", "x::b"} and st.file_status(m) == "fail"
    assert st.merge_parts(a, {**b, "rc": 124})["rc"] == 124
