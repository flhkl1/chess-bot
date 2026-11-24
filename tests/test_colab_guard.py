import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "policy"))
import colab_guard as G  # noqa: E402


def test_idle_release_after_the_job_ends():
    st = {"t0": 0.0}
    assert not G.check_idle(st, 100.0, True, 8, 25)            # job running
    assert not G.check_idle(st, 100.0 + 7 * 60, False, 8, 25)  # 7 min idle: wait
    assert G.check_idle(st, 100.0 + 8.1 * 60, False, 8, 25)    # 8.1 min idle: release
    assert not G.check_idle(st, 100.0 + 9 * 60, True, 8, 25)   # a new job resets the clock
    assert not G.check_idle(st, 100.0 + 9 * 60 + 300, False, 8, 25)


def test_grace_before_the_first_job():
    st = {"t0": 0.0}
    assert not G.check_idle(st, 20 * 60, False, 8, 25)         # setup still running (grace 25 min)
    assert G.check_idle(st, 26 * 60, False, 8, 25)             # never started: release


def test_heartbeat_and_release(capsys):
    rel = []
    G.start(jobs=("definitely-not-a-process-name-xyz",), idle_minutes=0.0005, heartbeat_s=0.05, grace_minutes=0.0005, release=lambda: rel.append(1))
    import time
    time.sleep(0.6)
    G._state["stop"] = True
    assert rel and "heartbeat" in capsys.readouterr().out
    G.finish(release=lambda: rel.append(2))
    assert rel[-1] == 2


def test_gpu_stats_without_nvidia_smi(monkeypatch):
    monkeypatch.setenv("PATH", "/nonexistent")
    assert G.gpu_stats() == (-1.0, -1.0, -1.0)


def test_finalize_marks_and_always_releases(tmp_path):
    rel = []
    G._state.update(t0=0.0, units_per_hour=1.0, out_dir=str(tmp_path), stop=False)
    G.finalize("FAILED boom", release=lambda: rel.append(1), flush=lambda: (_ for _ in ()).throw(RuntimeError("drive down")) if False else None)
    assert (tmp_path / "FAILED").read_text().startswith("FAILED boom") and rel == [1]
    # the flush itself fails: the runtime is still released (nested finally)
    rel.clear()
    def bad_flush():
        raise RuntimeError("drive down")
    try:
        G.finalize("DONE", release=lambda: rel.append(2), flush=bad_flush)
    except RuntimeError:
        pass
    assert rel == [2]


def test_guarded_interrupt_and_ok(tmp_path):
    rel = []
    G._state.update(t0=0.0, units_per_hour=1.0, out_dir=str(tmp_path), stop=False)
    with G.guarded("fine", release=lambda: rel.append(1), flush=lambda: None):
        pass
    assert rel == []
    try:
        with G.guarded("eval A", release=lambda: rel.append(3), flush=lambda: None):
            raise KeyboardInterrupt()
    except KeyboardInterrupt:
        pass
    assert rel == [3] and (tmp_path / "INTERRUPTED").exists()


def test_guarded_prints_the_raw_traceback(tmp_path, capsys):
    G._state.update(t0=0.0, units_per_hour=1.0, out_dir=str(tmp_path), stop=False)
    try:
        with G.guarded("probe", release=lambda: None, flush=lambda: None):
            raise ValueError("wandb: no API key configured")
    except ValueError:
        pass
    out = capsys.readouterr().out
    assert "ValueError: wandb: no API key configured" in out and "[error in probe]" in out


def test_trainwatch_ignores_a_nan_metric_next_to_a_finite_loss():
    """The false abort of 2026-11-18: a [val] line with 'tcp ... (<=5cm nan, n=0/12800)' and a finite loss must not stop a healthy run."""
    w = G.TrainWatch()
    assert w.feed("step 100/800 (ep 0.01)  loss 0.1330  gnorm 2.40  0.05 it/s  (gbatch 32)  mem 18.9G") is None
    assert w.feed("  [val] step 100  king_reach: loss 0.2100  tcp 69.6 mm (<=5cm nan, n=0/12800)  gap 11.2 mm  subtask ce 0.9 acc 40%") is None
    assert G.parse_train_line("  [val] step 100  king_reach: loss 0.2100  tcp 69.6 mm (<=5cm nan, n=0/12800)")["val_loss"] == 0.21


def test_trainwatch_aborts_on_a_real_nan():
    assert "non-finite loss" in G.TrainWatch().feed("step 7/800 (ep 0.00)  loss nan  gnorm 1.0  0.05 it/s")
    assert "non-finite gnorm" in G.TrainWatch().feed("step 7/800 (ep 0.00)  loss 0.5  gnorm inf  0.05 it/s")
    assert "non-finite val_loss" in G.TrainWatch().feed("  [val] step 100  king_reach: loss nan  tcp 1 mm")


def test_trainwatch_plateau_abort_only_with_evidence():
    w = G.TrainWatch(abort_step=300)
    for s in (5, 25, 50):
        assert w.feed(f"step {s}/800 (ep 0.00)  loss 0.900  gnorm 3.0  0.05 it/s") is None
    for s, v in ((100, 0.9), (200, 0.9), (300, 0.95)):
        w.feed(f"  [val] step {s}  king_reach: loss {v}  tcp 60 mm")
    reason = None
    for s in (275, 300):
        reason = w.feed(f"step {s}/800 (ep 0.04)  loss 0.880  gnorm 3.0  0.05 it/s") or reason
    assert reason and "not falling" in reason
    # a healthy run (loss halves, val improves) is never aborted
    h = G.TrainWatch(abort_step=300)
    h.feed("step 50/800 (ep 0.00)  loss 0.900  gnorm 3.0  0.05 it/s")
    for s, v in ((100, 0.5), (200, 0.3), (300, 0.2)):
        h.feed(f"  [val] step {s}  king_reach: loss {v}  tcp 60 mm")
    assert h.feed("step 300/800 (ep 0.04)  loss 0.200  gnorm 2.0  0.05 it/s") is None
