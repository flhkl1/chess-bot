"""tray_ledger.py (2026-12-18/20): the table slots a taken piece sits on, kept on disk; and the launch rule that empties a stale ledger."""
import glob
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "closed_loop"))
import tray_ledger as TL  # noqa: E402


def make(tmp_path, **kw):
    return TL.Ledger(file=str(tmp_path / "ledger.json"), game="g1", reset=False, **kw)


def test_save_and_load_round_trip(tmp_path):
    L = make(tmp_path)
    L.add(2, "p")
    L.add(5, "N", game="g2")
    L2 = make(tmp_path)
    assert L2.occupied() == {2, 5}
    assert L2.slots[5]["piece"] == "N" and L2.slots[5]["game"] == "g2"
    assert L2.taken_map() == {2: (False, "P"), 5: (True, "N")}


def test_missing_file_is_an_empty_ledger(tmp_path):
    assert make(tmp_path).occupied() == set()


def test_next_free_skips_used_slots_and_unreachable_ones(tmp_path):
    L = make(tmp_path)
    L.add(0, "p")
    L.add(1, "p")
    assert L.next_free(4) == 2
    assert L.next_free(4, ok=lambda i: i != 2) == 3
    assert L.next_free(4, first=3) == 3
    L.add(2, "p")
    L.add(3, "p")
    assert L.next_free(4) is None


def test_add_to_a_used_slot_is_refused_and_nothing_overwritten(tmp_path):
    L = make(tmp_path)
    L.add(0, "p")
    with pytest.raises(ValueError):
        L.add(0, "q")
    assert L.slots[0]["piece"] == "p"


def test_release_frees_the_slot_and_persists(tmp_path):
    L = make(tmp_path)
    L.add(0, "p")
    L.release(0)
    L.release(7)                       # an unknown slot is ignored
    assert make(tmp_path).occupied() == set()
    assert [h["op"] for h in L.history] == ["add", "release"]


def test_reset_empties_the_ledger_and_keeps_a_bak(tmp_path):
    L = make(tmp_path)
    L.add(0, "p")
    L.reset()
    assert L.occupied() == set() and make(tmp_path).occupied() == set()
    baks = glob.glob(str(tmp_path / "ledger.json.*.bak"))
    assert len(baks) == 1
    assert json.load(open(baks[0]))["slots"]["0"]["piece"] == "p"


def test_reset_at_construction(tmp_path):
    make(tmp_path).add(0, "p")
    L = TL.Ledger(file=str(tmp_path / "ledger.json"), reset=True)
    assert L.occupied() == set()


def test_damaged_file_is_set_aside_not_emptied(tmp_path):
    (tmp_path / "ledger.json").write_text("{not json")
    L = make(tmp_path)
    assert L.occupied() == set()
    assert len(glob.glob(str(tmp_path / "ledger.json.damaged.*"))) == 1


def test_off_switch_and_paths(monkeypatch, tmp_path):
    monkeypatch.setenv("CL_TRAY_LEDGER", "off")
    assert not TL.enabled()
    monkeypatch.setenv("CL_TRAY_LEDGER", str(tmp_path / "x.json"))
    assert TL.enabled() and TL.path() == str(tmp_path / "x.json")
    monkeypatch.delenv("CL_TRAY_LEDGER")
    assert TL.path_for_run(True, str(tmp_path)) == str(tmp_path / "tray_ledger_dry.json")
    assert TL.path_for_run(False, str(tmp_path)) == TL.DEFAULT


SLOTS = {2: dict(piece="p", game="g")}


def test_full_board_resets_a_non_empty_ledger(monkeypatch):
    monkeypatch.delenv("CL_TRAY_KEEP", raising=False)
    assert TL.should_reset(32, SLOTS)


def test_keep_env_keeps_the_ledger(monkeypatch):
    monkeypatch.setenv("CL_TRAY_KEEP", "1")
    assert not TL.should_reset(32, SLOTS)
    assert not TL.should_reset(32, SLOTS, keep_env="1")
    assert TL.should_reset(32, SLOTS, keep_env="0")


def test_not_a_full_board_or_empty_ledger_is_left_alone(monkeypatch):
    monkeypatch.delenv("CL_TRAY_KEEP", raising=False)
    assert not TL.should_reset(31, SLOTS)
    assert not TL.should_reset(32, {})
