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


SAMPLE = {"now": 1.0, "jobs": [
    {"id": 1, "name": "localci-aaaaaaaa-s0", "state": "running"},
    {"id": 2, "name": "localci-bbbbbbbb-s1", "state": "queued"},
    {"id": 3, "name": "localci-cccccccc-s0", "state": "done"},
    {"id": 4, "name": "localci-dddddddd-s2", "state": "cancelled"},
    {"id": 5, "name": "percep-train", "state": "running"},
]}


class _R:
    def __init__(self, rc=0, out="", err=""):
        self.returncode, self.stdout, self.stderr = rc, out, err


def test_only_queued_and_running_jobs_count_as_active():
    import json
    assert LF.active_shas(run=lambda *a, **k: _R(0, json.dumps(SAMPLE))) == {"aaaaaaaa", "bbbbbbbb"}


def test_a_dibs_failure_is_reported_not_treated_as_nothing_active():
    import pytest
    for bad in (_R(1, "", "daemon restarting"), _R(0, ""), _R(0, "not json"), _R(0, "{}"), _R(0, '{"jobs": [{"name": "x"}]}')):
        with pytest.raises(LF.DibsUnavailable):
            LF.active_shas(run=lambda *a, **k: bad)


def test_cleanup_removes_nothing_when_dibs_fails(tmp_path, monkeypatch):
    old = _mk(tmp_path, "aaaaaaaa1111", 3600)
    monkeypatch.setattr(LF.subprocess, "run", lambda *a, **k: _R(1, "", "boom") if a and a[0][:1] == ["dibs"] else _R(0))
    assert LF.cleanup_stale(base=tmp_path, repo=tmp_path) == []
    assert old.exists(), "a dibs failure must fail CLOSED: running gates' checkouts survive"


def test_sparse_patterns_are_anchored_so_results_ik_chess_is_not_checked_out():
    """An unanchored "ik_chess" also matched results/ik_chess: 610 MB of a 940 MB gate checkout (#304 follow-up)."""
    import importlib.util, pathlib
    spec = importlib.util.spec_from_file_location("lft", pathlib.Path(__file__).resolve().parents[1] / "tools" / "ci" / "local_fast_tier.py")
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    assert all(p.startswith("/") for p in m.SPARSE), m.SPARSE


def test_wait_for_slot_blocks_until_a_checkout_directory_goes_away(tmp_path):
    import importlib.util, pathlib
    spec = importlib.util.spec_from_file_location("lft", pathlib.Path(__file__).resolve().parents[1] / "tools" / "ci" / "local_fast_tier.py")
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    (tmp_path / "logs").mkdir(); a = tmp_path / "aaaa"; b = tmp_path / "bbbb"; a.mkdir(); b.mkdir()
    polls = []

    def fake_sleep(_):
        polls.append(1)
        if len(polls) == 2:
            a.rmdir()
    assert m.wait_for_slot(tmp_path, limit=2, poll=0, sleep=fake_sleep) == 2
    assert m.wait_for_slot(tmp_path, limit=2, poll=0, sleep=fake_sleep) == 0
    assert m.wait_for_slot(tmp_path, limit=1, poll=0, sleep=fake_sleep, exclude=b) == 0         # the gate's own directory does not count
def test_checkout_mb_counts_files(tmp_path):
    import importlib.util, pathlib
    spec = importlib.util.spec_from_file_location("lft", pathlib.Path(__file__).resolve().parents[1] / "tools" / "ci" / "local_fast_tier.py")
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    (tmp_path / "a").write_bytes(b"x" * 3_000_000)
    assert m.checkout_mb(tmp_path) == 3 and m.MAX_CHECKOUT_MB == 450


def test_sparse_patterns_keep_the_dirs_the_tests_read():
    """The unanchored patterns used to pull in hardware/simul_rail/tools by accident (test_simul_rail_calc reads layout_geometry.py there); anchoring dropped it and #313's gate went red."""
    import importlib.util, pathlib
    spec = importlib.util.spec_from_file_location("lft", pathlib.Path(__file__).resolve().parents[1] / "tools" / "ci" / "local_fast_tier.py")
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    assert "/hardware/simul_rail/" in m.SPARSE and "/dataset/tools/" in m.SPARSE
    assert "/results/structural/" in m.SPARSE      # test_after_session copies results/structural/antitip_clamp_margins_spm.json (the file `after_session clamp` reads at runtime); a sparse gate without it errored at setup (#411)
