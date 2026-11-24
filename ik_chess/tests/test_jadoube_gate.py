"""jadoube_gate.py (issues #112/#128): the revised acceptance gate (trigger 10 % of the square, target 3.5 mm) catches each failure kind. Pure logic on synthetic logs."""
import json, subprocess, sys
from pathlib import Path

GATE = Path(__file__).resolve().parents[1] / "scripts" / "jadoube_gate.py"


def run(tmp_path, rows, *extra):
    f = tmp_path / "l.json"
    f.write_text(json.dumps(dict(plies=[dict(ply=3, adjusts=rows)])))
    r = subprocess.run([sys.executable, str(GATE), str(f), *extra], capture_output=True, text=True)
    return r.returncode, r.stdout


def row(sq="e2", before=9.0, after=1.0, tilt=0.5, **kw):
    d = dict(sq=sq, err_before_mm=before, err_after_mm=after, tilt_after_deg=tilt, toppled=tilt > 10, worsened=after > before + 0.5, bystanders={})
    d.update(kw)
    return d


def test_pass(tmp_path):
    assert run(tmp_path, [row("e2"), row("d2", 12.0, 3.4)])[0] == 0           # 3.4 mm is within the 3.5 mm target


def test_toppled_fails(tmp_path):
    assert run(tmp_path, [row(tilt=40.0)])[0] == 1


def test_worsened_fails(tmp_path):
    assert run(tmp_path, [row(before=6.0, after=6.6)])[0] == 1


def test_bystander_fails(tmp_path):
    assert run(tmp_path, [row(bystanders={"w_P_1": 0.8})])[0] == 1


def test_recall_under_80_percent_fails(tmp_path):
    rows = [row("a2", 9, 1.0), row("b2", 9, 2.0), row("c2", 9, 4.0), row("d2", 9, 5.0), row("e2", 9, 1.0)]       # 3 of 5 within 3.5 mm = 60 %
    assert run(tmp_path, rows)[0] == 1


def test_pieces_under_the_trigger_are_not_counted_as_displaced(tmp_path):
    rows = [row("a2", 9, 1.0), row("b2", 4.0, 4.0)]            # b2 started under the 5.7 mm trigger and ended 4.0 mm: not part of the recall
    assert run(tmp_path, rows)[0] == 0


def test_trigger_scales_with_the_square(tmp_path):
    rows = [row("a2", 5.0, 4.5, worsened=False)]                # 5 mm is displaced on a 40 mm square (trigger 4.0) and ended 4.5 > 3.5 -> fail; on 57 mm (5.7) it is not displaced -> pass
    assert run(tmp_path, rows, "--square-mm", "40")[0] == 1
    assert run(tmp_path, rows)[0] == 0


def test_nothing_adjusted_but_pieces_displaced_fails(tmp_path):
    f = tmp_path / "l.json"
    f.write_text(json.dumps(dict(plies=[dict(ply=3, adjusts=[])], displaced=[dict(sq="e2", piece="w_P_4", start_mm=9.0, final_mm=9.0)])))
    assert subprocess.run([sys.executable, str(GATE), str(f)], capture_output=True, text=True).returncode == 1          # the vacuous pass that hid a robot doing nothing


def test_displaced_record_decides_recall(tmp_path):
    f = tmp_path / "l.json"
    f.write_text(json.dumps(dict(plies=[dict(ply=3, adjusts=[row()])], displaced=[dict(sq="e2", piece="a", start_mm=9.0, final_mm=1.0), dict(sq="d2", piece="b", start_mm=12.0, final_mm=2.0)])))
    assert subprocess.run([sys.executable, str(GATE), str(f)], capture_output=True, text=True).returncode == 0
