"""#467: `Motion._press` checked its lower approach column against the PIECES only (the clock was left out because the fingertip touches the button by design), so a heading whose jaw BODY hooks the clock body
was never rejected: long arm, 40 mm board, seed 5, black's e7e5 press at heading 150 deg jams the jaw 2-12 mm into the clock body until the tracking guard aborts. The press stops on button travel
(80 % of 6 mm), where the fingertip is still 5.2 mm above the clock top, so the column down to that stop can be checked against the clock body with no exemption; the buttons are not collision geoms.
The test puts heading 150 FIRST in the press order (not the only option): the check must reject it and fall back to another heading, and both presses must work."""
import sys
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.motion import Skills  # noqa: E402
from simtest import trace as _trace  # noqa: E402
from simtest.cases import Case  # noqa: E402
from simtest.runner import build  # noqa: E402


def _deg(y):
    return float((np.degrees(y) + 180.0) % 360.0 - 180.0)


def test_a_heading_whose_jaw_hooks_the_clock_body_is_rejected_and_the_press_falls_back(monkeypatch):
    chosen = []
    orig_press, orig_travel = Skills.press, Skills.travel

    def press(self, xy, who):
        real = self.yaw_order

        def heading_150_first(yaws, xy_):
            o = list(real(yaws, xy_))
            first = [y for y in o if abs(((_deg(y) - 150.0) + 180.0) % 360.0 - 180.0) < 1.0]
            return first + [y for y in o if y not in first]
        self.yaw_order = heading_150_first
        try:
            return orig_press(self, xy, who)
        finally:
            del self.yaw_order

    def travel(self, top, yaw, tilt, g, ladder, label="", **kw):
        if label == "travel_to_clock":
            chosen.append(_deg(yaw))
        return orig_travel(self, top, yaw, tilt, g, ladder, label=label, **kw)

    monkeypatch.setattr(Skills, "press", press)
    monkeypatch.setattr(Skills, "travel", travel)
    w, mo, pl, b = build(Case(seed=5, arm="long", square=0.040))
    _trace.attach(w, pl.skills, clear_every=0)
    res = []
    for u in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(u)
        r = pl.play(b, mv)
        b.push(mv)
        res.append((u, r.ok, r.phase, r.why))
    assert all(ok for _u, ok, _p, _w in res), res
    assert len(chosen) >= 2 and all(abs(((c - 150.0) + 180.0) % 360.0 - 180.0) > 1.0 for c in chosen[1:2]), f"press headings chosen {chosen}"
