"""The offline analysis scripts (ik_chess/scripts/analysis) on the REAL formats of Jack's runner (jack/long-arm-bringup 9a6c6e1f):
- calib/landing_long.json as `real/match/landing.py: Landing.save` writes it (a real partial file, tests/data/landing_long_real_partial.json);
- `tour_place` events as `real/match/tour.py` writes them through `Recorder.event` ({"t", "event", **record}), the tour.json / tour_check.json list;
- `robot_move` (loop.py: RobotTiming + done, over_cap), `fast_plan`, `wrist_aim`, `robot_miss`, `board_check` events (hands.py / loop.py).
The event dicts below are copied from those writers; if the runner changes a field name, update both."""
import importlib.util
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


def _load(name):
    spec = importlib.util.spec_from_file_location(name, HERE.parent / "scripts" / "analysis" / f"{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _event(t, kind, **kw):
    return json.dumps({"t": round(t, 3), "event": kind, **kw})


def test_landing_json_as_landing_save_writes_it():
    tl = _load("tour_landing")
    recs = tl.load(HERE / "data" / "landing_long_real_partial.json")
    d = json.loads((HERE / "data" / "landing_long_real_partial.json").read_text())
    assert set(recs) == set(d["err_mm"]) and len(recs) == 14
    st = tl.stats(recs)
    assert "14 squares" in st and "bias x" in st and "0 landed on the wrong square" in st
    xy = np.array(list(d["err_mm"].values()))
    assert np.isclose(np.median(np.hypot(*xy.T)), d["median_mm"], atol=0.8)       # the file's own median agrees with ours (it was taken over all squares incl. the unsaved ones)


def test_tour_place_events_and_tour_json(tmp_path):
    tl = _load("tour_landing")
    rec = [dict(square=s, landed_on=s, err_mm=[x, y], plan_s=0.4, motion_s=5.5) for s, x, y in [("e4", 1.2, -9.5), ("e5", -1.5, -9.1), ("d5", -1.3, -8.6)]]
    (tmp_path / "events.jsonl").write_text("\n".join(_event(10 + i, "tour_place", **r) for i, r in enumerate(rec)) + "\n" + _event(99, "board_check", what="x", ok=True, mismatch=[]) + "\n")
    chk = [dict(r, err_mm=[r["err_mm"][0] * 0.2, r["err_mm"][1] * 0.1]) for r in rec]
    (tmp_path / "tour_check.json").write_text(json.dumps(chk, indent=1) + "\n")
    a, b = tl.load(tmp_path), tl.load(tmp_path / "tour_check.json")
    assert sorted(a) == sorted(b) == ["d5", "e4", "e5"]
    assert all(np.hypot(*b[s]["err_mm"]) < np.hypot(*a[s]["err_mm"]) for s in a)


def test_match_per_move_table(tmp_path):
    mm = _load("match_moves")
    ev = [
        _event(1, "fast_plan", uci="e7e5", ok=True, plan_s=0.41, planned_motion_s=5.1, offsets=1),
        _event(2, "wrist_aim", uci="e7e5", square="e7", found=True, shift_mm=4.0, letter="p", conf=0.9, ms=80.0),
        _event(9, "robot_move", uci="e7e5", done=True, over_cap=False, ply=1, san="e5", read_s=0.5, engine_s=0.5, plan_s=0.41, motion_s=5.7, total_s=8.2, retried=False, by_hand=False),
        _event(10, "board_check", what="after my move", ok=True, mismatch=[]),
        _event(20, "fast_plan", uci="g8f6", ok=True, plan_s=0.4, planned_motion_s=5.1, offsets=1),
        _event(21, "robot_miss", uci="g8f6", square="g8"),
        _event(40, "robot_move", uci="g8f6", done=False, over_cap=True, ply=3, san="Nf6", read_s=0.5, engine_s=0.5, plan_s=0.8, motion_s=11.0, total_s=13.0, retried=True, by_hand=True),
        _event(41, "fast_plan", uci="b8c6", ok=False, why="no collision-free grasp"),
    ]
    p = tmp_path / "events.jsonl"
    p.write_text("\n".join(ev) + "\n")
    order, by = mm.moves(mm.load(p))
    assert order == ["e7e5", "g8f6", "b8c6"]
    r1, r2, r3 = (mm.row(u, by[u]) for u in order)
    assert r1[4] == "yes" and r1[5] == "yes" and r1[9] == "ok" and r1[3] == "1/1"
    assert r2[4] == "MISSED g8" and r2[5] == "by hand" and "OVER" in r2[7]
    assert r3[5] == "INCOMPLETE" and "FAILED" in r3[2]
