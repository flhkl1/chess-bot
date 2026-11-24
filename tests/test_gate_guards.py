"""Guards on the gate itself (#167). (1) A pytest COLLECTION error must turn a fast-tier shard red, not be skipped: `ci/run_fast.py` counts any non-zero exit (2 collection error, 4 usage error, 5 nothing collected) as a failure.
(2) A fixture a test needs must be COMMITTED: `ik_chess/real/tests/data/servo_fit_heldout_184503.npz` sat under the `data/` rule of .gitignore, existed on one machine and was missing on a clean checkout, where test_servo_fit
could not even be collected. Pure Python; the git checks run in a throwaway repo."""
import importlib.util
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("run_fast", ROOT / "ci" / "run_fast.py")
RF = importlib.util.module_from_spec(spec)
spec.loader.exec_module(RF)


def test_gate_is_red_for_collection_usage_and_empty_collection_exit_codes():
    for rc in (1, 2, 4, 5):
        assert not RF.gate_ok([0, rc, 0]), f"pytest exit {rc} must fail the gate"
    assert RF.gate_ok([0, 0])


def test_a_really_broken_test_file_exits_non_zero_from_pytest(tmp_path):
    (tmp_path / "test_broken.py").write_text("import module_that_does_not_exist_xyz\n\ndef test_x():\n    assert True\n")
    (tmp_path / "test_empty.py").write_text("x = 1\n")
    rc_broken = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", str(tmp_path / "test_broken.py")], capture_output=True).returncode
    rc_empty = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", str(tmp_path / "test_empty.py")], capture_output=True).returncode
    assert rc_broken == 2 and rc_empty == 5, (rc_broken, rc_empty)
    assert not RF.gate_ok([rc_broken]) and not RF.gate_ok([rc_empty])


def ignored_untracked_test_files(root):
    """Data files that exist on disk under a tests/ directory but are git-IGNORED (or untracked): a fixture that exists on this machine and not on a clean checkout (new .py files are not fixtures). On a clean checkout (the
    local-CI worktree) ignored files do not exist at all: there the same hole shows as a collection error (exit 2) in the shard, which `gate_ok` fails; this guard catches it on the machine that has the file, before the push."""
    out = subprocess.run(["git", "ls-files", "--others", "--exclude-standard", "--ignored"], cwd=root, capture_output=True, text=True, check=True).stdout.split("\n")
    out += subprocess.run(["git", "ls-files", "--others", "--exclude-standard"], cwd=root, capture_output=True, text=True, check=True).stdout.split("\n")
    return sorted({f for f in out if f and ("/tests/" in "/" + f) and "__pycache__" not in f and not f.endswith((".pyc", ".py")) and ".pytest_cache" not in f})


def _git(root, *a):
    subprocess.run(["git", *a], cwd=root, check=True, capture_output=True)


def test_the_fixture_guard_is_red_for_an_ignored_fixture_and_green_once_committed(tmp_path):
    _git(tmp_path, "init", "-q")
    (tmp_path / ".gitignore").write_text("data/\n")
    d = tmp_path / "ik_chess" / "real" / "tests" / "data"
    d.mkdir(parents=True)
    (d / "servo_fit_heldout.npz").write_text("x")
    assert ignored_untracked_test_files(tmp_path) == ["ik_chess/real/tests/data/servo_fit_heldout.npz"]          # RED: the servo_fit case
    _git(tmp_path, "add", "-f", "ik_chess/real/tests/data/servo_fit_heldout.npz")
    assert ignored_untracked_test_files(tmp_path) == []                                                       # GREEN once force-added


def test_this_repo_has_no_ignored_or_untracked_fixture_under_a_tests_directory():
    bad = ignored_untracked_test_files(ROOT)
    assert not bad, "fixtures that exist here but are not committed (a clean checkout will not have them): " + ", ".join(bad)


def test_run_fast_refuses_to_run_without_pytest_timeout(tmp_path):
    """No silent drop of the per-test timeout: without pytest-timeout the runner exits with a clear message (RUN_FAST_NO_TIMEOUT=1 overrides knowingly)."""
    import os
    (tmp_path / "pytest_timeout.py").write_text("raise ImportError('hidden for the test')\n")
    env = {**os.environ, "PYTHONPATH": str(tmp_path)}
    env.pop("RUN_FAST_NO_TIMEOUT", None)
    r = subprocess.run([sys.executable, str(ROOT / "ci" / "run_fast.py"), "--shard", "999/1000"], capture_output=True, text=True, env=env, cwd=ROOT)
    assert r.returncode != 0 and "pytest-timeout is not installed" in (r.stdout + r.stderr), (r.returncode, r.stderr[-300:])
    r = subprocess.run([sys.executable, str(ROOT / "ci" / "run_fast.py"), "--shard", "999/1000"], capture_output=True, text=True, env={**env, "RUN_FAST_NO_TIMEOUT": "1"}, cwd=ROOT)
    assert r.returncode == 0, r.stderr[-300:]


def test_per_shard_ram_comes_from_the_commits_map_and_the_env_overrides_all():
    spec = importlib.util.spec_from_file_location("local_fast_tier", ROOT / "tools" / "ci" / "local_fast_tier.py")
    lf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lf)
    m = {"default": "3G", "4": "5G"}
    assert [lf.shard_mem(m, i, env={}) for i in range(5)] == ["3G", "3G", "3G", "3G", "5G"]
    assert lf.shard_mem({}, 2, env={}) == "3G"
    assert lf.shard_mem(m, 4, env={"LOCALCI_MEM": "2G"}) == "2G"
