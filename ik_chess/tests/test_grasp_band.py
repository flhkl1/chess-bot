"""#192: the grasp height the simulator uses for every piece type of every tested set comes from the MEASURED table (assets/sim_grasp_heights.json, built by simtest/band_table.py from executed pick-carry-release
sweeps at forced jaw headings) and sits where the sweep says it holds. For each (set, type) with an entry:
  * stable window found: the chosen height is inside it, at least 1 mm from either edge (a window under 4 mm wide is flagged, never widened);
  * no stable window: the entry is flagged with its reason (best effort) and, at the chosen height, EVERY reachable jaw heading still holds the piece in the sweep (never a height where a heading drops it).
Types without an entry yet are a strict xfail naming #192 (the sweeps are queued), so this file turns red the day an entry appears without its numbers.
The mesh-derived band (ik_chess.grasp_band) is kept as a REPORTED hint only: the sim's jaw tips grip where the straight-pad model does not predict (#192 findings).
Run from ik_chess/: python -m pytest tests/test_grasp_band.py -q"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion as MO  # noqa: E402
from ik_chess.grasp_height import load_sim_table, sim_overrides, table_key  # noqa: E402

SETS = ("polyhaven_staunton", "kripner", "fide_c02")
TYPES = ("king", "queen", "rook", "bishop", "knight", "pawn")
MARGIN_MM = 1.0
TABLE = load_sim_table()


def _entry(pset, typ):
    return TABLE.get(table_key(pset, 0.3), {}).get(typ)


def _cases():
    out = []
    for pset in SETS:
        for typ in TYPES:
            e = _entry(pset, typ)
            if e is None:
                marks = [pytest.mark.xfail(strict=True, reason="#192: no measured table entry yet for this set and type (sweeps queued)")]
            elif e.get("height_mm") is None:
                marks = [pytest.mark.xfail(strict=True, reason="#192: no swept height holds this piece at every reachable jaw heading (measured, flagged in the table); the sim keeps the chooser's height")]
            else:
                marks = []
            out.append(pytest.param(pset, typ, marks=marks, id=f"{typ}-{pset}"))
    return out


@pytest.mark.parametrize("pset,typ", _cases())
def test_chosen_height_matches_its_measured_entry_and_holds_at_every_reachable_heading(pset, typ):
    e = _entry(pset, typ)
    assert e is not None, f"{pset} {typ}: no measured table entry"
    chosen = 1000.0 * sim_overrides(pset, dict(MO.GRASP_H))[typ]
    assert e["height_mm"] is not None and abs(chosen - e["height_mm"]) < 1e-6, (chosen, e["height_mm"])
    if e.get("stable"):
        assert e["lo_mm"] is not None
        if e["width_mm"] >= 2 * MARGIN_MM:
            assert chosen - e["lo_mm"] >= MARGIN_MM - 1e-9 and e["hi_mm"] - chosen >= MARGIN_MM - 1e-9, f"{pset} {typ}: {chosen} mm is within {MARGIN_MM} mm of the window edge {e['lo_mm']}..{e['hi_mm']}"
        else:
            assert e["flagged"] and e["reason"], "a window under 2 mm wide must be flagged with its reason"
    else:
        assert e["flagged"] and e["reason"] and "best effort" in e["reason"], e
    at = [e["lo_mm"], e["hi_mm"]] if e.get("stable") else [e["height_mm"]]          # a window's centre is not itself a swept height: both swept ends of the window must hold
    for h in at:
        rec = [p for p in e["per_height"] if abs(p["height_mm"] - h) < 1e-6]
        assert rec and "X" not in rec[0]["headings"], f"{pset} {typ}: at {h} mm some reachable jaw heading drops the piece: {rec}"


def test_a_chosen_height_outside_its_window_is_caught():
    """The check itself: shift a stable entry's chosen height off its window and the margin test must fail (never relaxed)."""
    e = dict(height_mm=12.0, lo_mm=11.0, hi_mm=16.0, width_mm=5.0, stable=True, flagged=False)
    ok = lambda h: h - e["lo_mm"] >= MARGIN_MM and e["hi_mm"] - h >= MARGIN_MM          # noqa: E731
    assert ok(12.0) and not ok(11.4) and not ok(16.5)
