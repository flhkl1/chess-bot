"""jadoube_gate.py (issues #112/#128): the acceptance gate catches each failure kind. Pure logic on synthetic play_game logs."""
import json, subprocess, sys
from pathlib import Path

GATE = Path(__file__).resolve().parents[1] / "scripts" / "jadoube_gate.py"


def run(tmp_path, rows):
    f = tmp_path / "l.json"
    f.write_text(json.dumps(dict(plies=[dict(ply=3, adjusts=rows)])))
    r = subprocess.run([sys.executable, str(GATE), str(f)], capture_output=True, text=True)
    return r.returncode, r.stdout


def row(sq="e2", before=5.0, after=1.0, tilt=0.5, **kw):
    d = dict(sq=sq, err_before_mm=before, err_after_mm=after, tilt_after_deg=tilt, toppled=tilt > 10, worsened=after > before + 0.5, bystanders={})
    d.update(kw)
    return d


def test_pass(tmp_path):
    assert run(tmp_path, [row("e2"), row("d2", 6.0, 1.9)])[0] == 0


def test_toppled_fails(tmp_path):
    assert run(tmp_path, [row(tilt=40.0)])[0] == 1


def test_worsened_fails(tmp_path):
    assert run(tmp_path, [row(before=3.5, after=4.1)])[0] == 1


def test_bystander_fails(tmp_path):
    assert run(tmp_path, [row(bystanders={"w_P_1": 0.8})])[0] == 1


def test_recall_under_80_percent_fails(tmp_path):
    rows = [row("a2", 5, 1.0), row("b2", 5, 1.5), row("c2", 5, 2.5), row("d2", 5, 2.9), row("e2", 5, 1.0)]       # 3 of 5 within 2 mm = 60 %
    assert run(tmp_path, rows)[0] == 1
