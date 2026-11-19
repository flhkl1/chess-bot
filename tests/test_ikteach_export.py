import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "ikteach"))
from export_lerobot import accept, instruction, resample  # noqa: E402


def test_resample_endpoints_and_length():
    a = np.arange(10, dtype=np.float32)[:, None] * np.ones((1, 6), np.float32)
    r = resample(a, 0.08, 30)
    assert abs(r[0, 0]) < 1e-6 and abs(r[-1, 0] - 9) < 0.5
    assert abs(len(r) - (9 * 0.08 * 30 + 1)) <= 1
    assert np.all(np.diff(r[:, 0]) >= 0)


def test_instruction_variants():
    ev = [{"type": "ply_start", "text": "g1f3"}]
    assert instruction({"kind": "normal", "san": "Nf3"}, ev, "N") == "Move the knight from g1 to f3"
    assert instruction({"kind": "capture", "san": "Nxe5"}, [{"type": "ply_start", "text": "f3e5"}], "N").startswith("Capture on e5")
    assert instruction({"kind": "castle", "san": "O-O-O"}, ev, "K") == "Castle queenside"
    assert instruction({"kind": "castle", "san": "O-O"}, ev, "K") == "Castle kingside"
    assert "promote to a queen" in instruction({"kind": "normal", "san": "e8=Q"}, [{"type": "ply_start", "text": "e7e8"}], "P")


def _ply(**k):
    d = dict(ok=True, knocked=[], state_restores=0, err_mm=3.0, phase="", retries=0)
    d.update(k)
    return d


def test_accept_rules():
    assert accept(_ply(), [], False, False) == []
    assert accept(_ply(ok=False, phase="grasp"), [], False, False)[0].startswith("failed")
    assert "knock" in accept(_ply(knocked=["b_P_6"]), [], False, False)
    assert "state_restore" in accept(_ply(state_restores=1), [], False, False)
    assert "arbiter:TELEPORT" in accept(_ply(), [dict(rule="TELEPORT", severity="violation")], False, False)
    assert accept(_ply(), [dict(rule="HOVER", severity="warning")], False, False) == []
    assert "placement_error" in accept(_ply(err_mm=23.0), [], False, False)
    assert "placement_error" in accept(_ply(err_mm=float("nan")), [], False, False)
    # an injected perturbation that the planner corrected keeps its larger error
    assert accept(_ply(err_mm=23.0, retries=1), [], True, True) == []
    assert "placement_error" in accept(_ply(err_mm=23.0), [], True, False)
    assert "knock" in accept(_ply(err_mm=23.0, knocked=["x"]), [], True, True)


def test_capture_names_the_moving_piece_not_the_captured_one():
    ev = [{"type": "ply_start", "text": "f3d5"}]
    assert instruction({"kind": "capture", "san": "Nxd5"}, ev, "P") == "Capture on d5 with the knight from f3"
    assert instruction({"kind": "capture", "san": "exd5"}, [{"type": "ply_start", "text": "e4d5"}], "N") == "Capture on d5 with the pawn from e4"


def test_settle_warning_alone_is_accepted_but_a_violation_is_not():
    settle = dict(rule="SETTLE", severity="warning", ply=5)
    assert accept(_ply(), [settle], False, False) == []
    tele = dict(rule="TELEPORT", severity="violation", ply=5)
    assert accept(_ply(), [settle, tele], False, False) == ["arbiter:TELEPORT"]


def test_trace_based_touch_metrics_reject_nontarget_motion_and_large_drag_only():
    assert accept(_ply(), [], False, False, touch=dict(nontarget_max_mm=0.2, drag=[])) == []
    assert "nontarget_moved" in accept(_ply(), [], False, False, touch=dict(nontarget_max_mm=0.9, drag=[]))
    assert "drag" in accept(_ply(), [], False, False, touch=dict(nontarget_max_mm=0.0, drag=[["w_P_1", 2.4]]))
    # 0.5 to 2 mm of drag is a warning, not a rejection
    assert accept(_ply(), [], False, False, touch=dict(nontarget_max_mm=0.0, drag=[["w_K_0", 0.86], ["w_R_1", 1.9]])) == []
    assert accept(_ply(), [], False, False, touch=None) == []                    # no touch file: not checked (the exporter warns)
    # the placement-error gate still applies on top of a tolerated small drag
    assert "placement_error" in accept(_ply(err_mm=23.0), [], False, False, touch=dict(nontarget_max_mm=0.0, drag=[["w_K_0", 1.0]]))


def test_drag_of_the_scan_recentre_or_an_injected_nudge_is_exempt_but_unintended_drag_is_not():
    rec = dict(nontarget_max_mm=0.0, drag=[["w_K_0", 5.2, "b"], ["b_P_3", 3.1, "a"]])
    assert accept(_ply(), [], False, False, touch=rec) == []
    assert accept(_ply(), [], False, False, touch=dict(nontarget_max_mm=0.0, drag=[["w_K_0", 5.2, "b"], ["w_N_0", 2.6, "c"]])) == ["drag"]
    assert accept(_ply(), [], False, False, touch=dict(nontarget_max_mm=0.0, drag=[["b_K_0", 1.2, "c"]])) == []       # 0.5-2 mm unintended: warning only
    assert "nontarget_moved" in accept(_ply(), [], False, False, touch=dict(nontarget_max_mm=0.9, drag=[["w_K_0", 5.2, "b"]]))
