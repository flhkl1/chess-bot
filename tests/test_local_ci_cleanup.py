"""local_fast_tier.py must not leak its ~930 MB throwaway checkouts: leftovers from killed runs are removed at the next start, a checkout a queued/running job still needs (or a fresh one of a concurrent run) is kept, logs are never touched.
Pure Python (no dibs, no git worktrees: the checkouts here are plain directories)."""
import importlib.util
import os
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("local_fast_tier", ROOT / "tools" / "ci" / "local_fast_tier.py")
LF = importlib.util.module_from_spec(spec)
spec.loader.exec_module(LF)


def _mk(base, name, age_s):
    d = base / name
    (d / "ik_chess").mkdir(parents=True)
    (d / "ik_chess" / "x.py").write_text("x")
    t = time.time() - age_s
    os.utime(d, (t, t))
    return d


def test_stale_old_checkout_is_removed_and_the_rest_is_kept(tmp_path):
    old_stale = _mk(tmp_path, "aaaaaaaa1111", 3600)
    old_active = _mk(tmp_path, "bbbbbbbb2222", 3600)          # a job for bbbbbbbb is still queued
    fresh = _mk(tmp_path, "cccccccc3333", 30)                 # a concurrent run between checkout and submit
    logs = tmp_path / "logs" / "aaaaaaaa1111"
    logs.mkdir(parents=True)
    (logs / "shard0.log").write_text("log")
    assert LF.stale_dirs(tmp_path, {"bbbbbbbb"}) == [old_stale]
    gone = LF.cleanup_stale(base=tmp_path, active={"bbbbbbbb"}, repo=tmp_path)
    assert gone == [str(old_stale)]
    assert not old_stale.exists() and old_active.exists() and fresh.exists()
    assert (logs / "shard0.log").exists(), "logs must survive the cleanup"


def test_nothing_to_clean_is_fine(tmp_path):
    assert LF.cleanup_stale(base=tmp_path / "missing", active=set(), repo=tmp_path) == []
