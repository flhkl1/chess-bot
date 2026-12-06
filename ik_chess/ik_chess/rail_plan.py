"""Rail-aware stop choice (#220): which carriage stop serves a square.

The default is the board's station. When the arm cannot grasp a square from where the carriage is (tilt above the limit, out of the pan range) the carriage SLIDES to the nearest legal stop that can. The
test is `reach(xy, name, x_m)`, the planner's own IK/tilt filter (Skills.reachable_at), not a table of squares: the choice is computed, so it follows the arm, the layout and the shoulder floor.

Order of candidates for one square: the carriage's current x (no move at all), then the station and outward from it in +-step_m alternating, up to max_slide_m from the station, all inside the legal travel
[lo_m, hi_m] (rail_stops.py). The first that reaches wins, so the slide is the shortest that works. A square no legal stop reaches raises NoStop (the planner turns it into a Fail with the numbers).
Pure Python: no MuJoCo here."""
from __future__ import annotations

from typing import Callable


class NoStop(RuntimeError):
    pass


class RailStopChooser:
    def __init__(self, reach: Callable, station_m: Callable[[], float], lo_m: float, hi_m: float, step_m=0.015, max_slide_m=0.45):
        self.reach, self.station_m, self.lo, self.hi = reach, station_m, lo_m, hi_m
        self.step, self.max_slide = step_m, max_slide_m
        self.banned: set = set()
        self.log: list = []                       # (xy, x_stop_m, slide_from_station_mm, evaluated) per decision

    def ban(self, xy, x_m):
        """A stop that the full planner (collisions) rejected after the IK filter accepted it: not offered again for this square."""
        self.banned.add((round(float(xy[0]), 4), round(float(xy[1]), 4), round(float(x_m), 3)))

    def candidates(self, current_m: float):
        st = float(self.station_m())
        out = [float(current_m)]
        n = int(self.max_slide / self.step)
        out.append(st)
        for i in range(1, n + 1):
            out += [st + i * self.step, st - i * self.step]
        seen = []
        for x in out:
            if self.lo - 1e-9 <= x <= self.hi + 1e-9 and all(abs(x - s) > 1e-6 for s in seen):
                seen.append(x)
        return seen

    def stop_for(self, xy, name, current_m: float) -> float:
        st = float(self.station_m())
        tried = 0
        for x in self.candidates(current_m):
            if (round(float(xy[0]), 4), round(float(xy[1]), 4), round(x, 3)) in self.banned:
                continue
            tried += 1
            if self.reach(xy, name, x):
                self.log.append((tuple(map(float, xy[:2])), x, round(abs(x - st) * 1000, 1), tried))
                return x
        raise NoStop(f"no legal carriage stop within {self.max_slide * 1000:.0f} mm of the station x = {st:+.3f} m (travel [{self.lo:+.3f}, {self.hi:+.3f}] m) reaches ({xy[0] * 1000:.0f}, {xy[1] * 1000:.0f}) mm "
                     f"at the tilt limit ({tried} stops tried)")
