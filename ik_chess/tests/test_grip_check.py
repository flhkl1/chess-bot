"""The grip check (ik_chess.grip_check): pure state machine on constructed gripper traces, the shared piece-lost predicate, and the calibration check against the real Nov 21 runs (runs/*/joints.jsonl, committed).
Run from ik_chess/: python -m pytest tests/test_grip_check.py -q"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.grip_check import PIECE_LOST_MARGIN, REAL_PARAMS, GripWatch, analyse_trace, piece_lost  # noqa: E402

import gzip  # noqa: E402

TRACES = json.load(gzip.open(Path(__file__).parent / "data" / "grip_traces_nov21.json.gz", "rt"))["traces"]          # gripper channel of the Nov 21 runs (runs/ is not in every checkout)
LABELS = json.loads((Path(__file__).parent / "data" / "grip_check_nov21_labels.json").read_text())
DT = 0.04


def _rows(segments):
    """segments: [(seconds, cmd0, cmd1, meas_fn)]: gripper command ramps cmd0 -> cmd1; meas_fn(cmd, prev_meas) -> meas. Returns joints.jsonl-like rows."""
    rows, t, meas = [], 0.0, segments[0][1]
    for secs, c0, c1, fn in segments:
        n = max(1, int(round(secs / DT)))
        for k in range(n):
            c = c0 + (c1 - c0) * (k + 1) / n
            meas = fn(c, meas)
            t += DT
            rows.append({"t": round(t, 3), "cmd": [0, 0, 0, 0, 0, c], "meas": [0, 0, 0, 0, 0, meas]})
    return rows


def _follow(c, m):                                  # a free jaw: follows the command with a small lag
    return m + 0.6 * (c - m)


def _stall_at(angle):                               # the jaw is stopped by a piece at `angle`
    return lambda c, m: max(c if c > angle else angle, m + 0.6 * (c - m)) if m > angle else angle


def _close_then_hold(stall, hold_s=3.0, squeeze=0.03):
    return [(1.0, 0.1, 0.1, _follow), (1.2, 0.1, -0.17, _stall_at(stall)), (0.3, -0.17, stall - squeeze, _stall_at(stall)), (hold_s, stall - squeeze, stall - squeeze, _stall_at(stall))]


def test_a_stall_at_a_piece_width_is_holding():
    ev = analyse_trace(_rows(_close_then_hold(-0.03)))
    assert ev and ev[0]["event"] == "grip_close" and ev[0]["verdict"] == "holding"
    assert abs(ev[0]["stall"] + 0.03) < 0.01


def test_a_jaw_that_follows_the_command_to_the_end_closed_on_nothing():
    ev = analyse_trace(_rows([(1.0, 0.1, 0.1, _follow), (1.4, 0.1, -0.17, _follow), (1.0, -0.17, -0.17, _follow)]))
    assert [e["verdict"] for e in ev if e["event"] == "grip_close"] == ["nothing"]


def test_a_stall_at_a_nearly_open_jaw_is_a_false_contact_not_a_hold():
    ev = analyse_trace(_rows(_close_then_hold(0.09, squeeze=0.0)[:2] + [(2.0, -0.17, -0.17, _stall_at(0.09))]))
    assert [e["verdict"] for e in ev if e["event"] == "grip_close"] == ["false_contact"]


def test_a_false_contact_is_reported_once_not_on_every_tick():
    ev = analyse_trace(_rows([(1.0, 0.1, 0.1, _follow), (1.2, 0.1, -0.17, _stall_at(0.09)), (6.0, -0.17, -0.17, _stall_at(0.09))]))
    assert len([e for e in ev if e["event"] == "grip_close"]) == 1


def test_a_stall_near_the_closed_end_is_not_a_hold_but_a_small_piece_is():
    assert analyse_trace(_rows(_close_then_hold(-0.15, hold_s=1.0)))[0]["verdict"] == "nothing"
    assert analyse_trace(_rows(_close_then_hold(-0.11, hold_s=1.0)))[0]["verdict"] == "holding"          # the knight's -0.111 on the real jaw


def test_the_jaw_closing_further_while_carrying_is_a_lost_piece():
    rows = _rows(_close_then_hold(-0.03, hold_s=1.0) + [(0.5, -0.06, -0.17, lambda c, m: max(c, m - 0.05)), (1.0, -0.17, -0.17, _follow)])
    kinds = [e["event"] for e in analyse_trace(rows)]
    assert "grip_close" in kinds and "grip_lost" in kinds


def test_release_reports_a_stable_hold():
    rows = _rows(_close_then_hold(-0.03, hold_s=2.0) + [(1.0, -0.06, 0.1, _follow)])
    end = [e for e in analyse_trace(rows) if e["event"] == "grip_hold_end"]
    assert end and end[0]["stable"] and not end[0]["lost"]


def test_the_load_is_carried_into_the_hold_summary_but_never_changes_the_verdict():
    rows = _rows(_close_then_hold(-0.03, hold_s=2.0) + [(1.0, -0.06, 0.1, _follow)])
    for r in rows:
        r["load"] = [0, 0, 0, 0, 0, 12.5]
    ev = analyse_trace(rows)
    assert [e for e in ev if e["event"] == "grip_hold_end"][0]["load_mean"] == 12.5
    assert [e["verdict"] for e in ev if e["event"] == "grip_close"] == ["holding"]


def test_garbage_input_never_raises():
    w = GripWatch(REAL_PARAMS)
    for args in ((0, float("nan"), 0.1), ("a", 1, 2), (1, None, 3), (2, 0.1, 0.1, "x")):
        assert w.update(*args) == []


def test_piece_lost_is_the_shared_predicate_with_the_pr_201_semantics():
    assert piece_lost(0.51, 0.60) and not piece_lost(0.53, 0.60)          # margin 0.08 rad: closing 0.09 beyond the holding angle is lost, 0.07 is not
    assert not piece_lost(0.60, 0.60) and piece_lost(0.50, 0.60, margin=0.05) and not piece_lost(0.50, 0.60, margin=0.15)
    assert PIECE_LOST_MARGIN == 0.08


def _events(run):
    return analyse_trace([{"t": t, "cmd": [0] * 5 + [c], "meas": [0] * 5 + [m]} for t, c, m in TRACES[run]])


def _closes(run):
    return [e for e in _events(run) if e["event"] == "grip_close"]


def _verdict_class(v):
    return "pos" if v == "holding" else "neg"


def test_nov21_real_logs_confusion_counts():
    """Calibration check against the real runs (in-sample, see the labels file): positives = a piece between the jaws."""
    tp = fp = fn = tn = 0
    wrong = []
    for run, truths in LABELS.items():
        if run.startswith("_"):
            continue
        got = _closes(run)
        assert len(got) == len(truths), (run, len(got), len(truths))
        for g, truth in zip(got, truths):
            pred_pos, truth_pos = g["verdict"] == "holding", truth == "hold"
            tp += pred_pos and truth_pos
            fp += pred_pos and not truth_pos
            fn += (not pred_pos) and truth_pos
            tn += (not pred_pos) and not truth_pos
            if pred_pos != truth_pos:
                wrong.append((run, truth, g["verdict"]))
    assert (tp, fp, fn, tn) == (14, 1, 0, 5), (tp, fp, fn, tn, wrong)
    assert wrong == [("20261121_154744", "empty_carry", "holding")], wrong          # the KNOWN limit: position alone cannot see the 15:47 empty carry (it needs the load or the wrist check)


def test_nov21_the_piece_that_squirted_out_during_the_carry_is_flagged_lost():
    ev = _events("20261121_153226")
    assert any(e["event"] == "grip_lost" for e in ev), ev


def test_nov21_clean_holds_report_a_stable_carry():
    for run in ("20261121_160131", "20261121_161132", "20261121_161454", "20261121_181755"):
        end = [e for e in _events(run) if e["event"] == "grip_hold_end"]
        assert end and all(e["stable"] for e in end), (run, end)


def test_the_sim_jaw_of_a_real_pawn_pick_reads_holding_not_nothing():
    """Trace of the SIM gripper during a real kripner pawn pick (dibs 6232: cmd/meas of every 3rd tick, rad): the jaw stalls 0.008 rad ABOVE the sim's own 4 mm 'closed on nothing' angle while the command reaches its
    floor, then the hold squeezes it a little further. The first version never saw a stall (pad creep) and read this as 'nothing' (test_grip_check_sim red, 2026-11-25)."""
    from ik_chess.grip_check import sim_params
    g_nothing, g_open = -0.1515, 0.5635
    rows = [(2.50, 0.2, 0.2), (2.56, 0.18, 0.19), (2.62, 0.16, 0.17), (2.68, 0.0879, 0.1056), (2.74, 0.0159, 0.0455), (2.80, -0.0561, -0.0393), (2.86, -0.1281, -0.115), (2.92, -0.1932, -0.1497), (2.98, -0.1932, -0.1567), (3.04, -0.1932, -0.1587), (3.10, -0.1932, -0.1598)]
    ev = analyse_trace([{"t": t, "cmd": [0] * 5 + [c], "meas": [0] * 5 + [m]} for t, c, m in rows], sim_params(-0.17, g_nothing, g_open))
    assert [e["verdict"] for e in ev if e["event"] == "grip_close"] == ["holding"], ev


def test_the_sim_jaw_closing_on_air_reads_nothing():
    from ik_chess.grip_check import sim_params
    rows = [(2.5, 0.2, 0.2), (2.56, 0.1, 0.12), (2.62, 0.0, 0.04), (2.68, -0.08, -0.04), (2.74, -0.15, -0.11), (2.80, -0.17, -0.1618), (2.86, -0.2, -0.17), (2.92, -0.2, -0.17), (2.98, -0.2, -0.17)]
    ev = analyse_trace([{"t": t, "cmd": [0] * 5 + [c], "meas": [0] * 5 + [m]} for t, c, m in rows], sim_params(-0.17, -0.1515, 0.5635))
    assert [e["verdict"] for e in ev if e["event"] == "grip_close"] == ["nothing"], ev
