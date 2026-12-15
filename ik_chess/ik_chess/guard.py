"""Contact detectors for a guarded move (#261, #451), pure numpy, no simulator or robot imports so the sim planner and a real runner can share them.

A guarded move drives the arm along a path slowly and stops at the first CONTACT (Will and Grossman 1975; Mason 1981). Contact is detected from what a real arm reports: the measured position against
the commanded one. A rule on one or two ticks is wrong on a real servo: its readings are quantised (an STS3215 count is 0.088 deg, about 0.5 mm at the TCP) and repeat for a tick or two at 60 Hz (the
2-tick jaw-contact rule of the long arm fired on repeated readings, 2026-12-03), and the free-descent lag is large and depends on the pose (2-6 deg on the elbow, #439). So the test is on PROGRESS over a
WINDOW and must be SUSTAINED: over the last `win` ticks the commanded advance must be at least `min_cmd` while the measured advance is below `frac` of it, for `sustain` consecutive ticks. In a free descent
the measured advance equals the commanded one whatever the absolute lag, a repeated reading flattens it for a tick or two inside the window only, and no baseline or steady-lag wait is needed."""
from __future__ import annotations

from collections import deque

import numpy as np


class WindowedStallDetector:
    """Scalar progress detector (e.g. TCP height in mm, descending: advance = earlier value minus latest). update(measured, commanded) -> True once the stall is sustained.
    Choose `win` so that `min_cmd` spans several sensor counts (about 2 counts or more); defaults suit the sim at 4 mm/s and 50 Hz (12 ticks = 0.96 mm commanded)."""

    def __init__(self, win=12, min_cmd=0.8, frac=0.3, sustain=3):
        self.win, self.min_cmd, self.frac, self.sustain = int(win), float(min_cmd), float(frac), int(sustain)
        self.m, self.c, self.n = deque(maxlen=self.win + 1), deque(maxlen=self.win + 1), 0

    def update(self, measured, commanded):
        self.m.append(float(measured))
        self.c.append(float(commanded))
        if len(self.m) <= self.win:
            return False
        dc = self.c[0] - self.c[-1]
        dm = self.m[0] - self.m[-1]
        self.n = self.n + 1 if (dc >= self.min_cmd and dm < self.frac * dc) else 0
        return self.n >= self.sustain


class JointStallDetector:
    """The same test per joint, for a runner that has joint readings but not forward kinematics at hand, or whose joints have very different lag and resolution: `win`, `min_cmd`, `frac` are per-joint
    arrays (or scalars). Contact = every joint that was commanded to move at least its `min_cmd[j]` over the window advanced less than `frac[j]` of its command, sustained for `sustain` ticks, and at
    least one joint was commanded to move. update(q_measured, q_commanded) -> True once sustained. A joint that was not commanded to move does not vote."""

    def __init__(self, n_joints, win=12, min_cmd=0.002, frac=0.3, sustain=3):
        def per(x):
            a = np.broadcast_to(np.asarray(x, float), (n_joints,)).copy()
            return a
        self.min_cmd, self.frac = per(min_cmd), per(frac)
        self.win, self.sustain = int(np.max(per(win))), int(sustain)
        self.m, self.c, self.n = deque(maxlen=self.win + 1), deque(maxlen=self.win + 1), 0

    def update(self, q_measured, q_commanded):
        self.m.append(np.asarray(q_measured, float).copy())
        self.c.append(np.asarray(q_commanded, float).copy())
        if len(self.m) <= self.win:
            return False
        dc = np.abs(self.c[-1] - self.c[0])
        dm = np.abs(self.m[-1] - self.m[0])
        moving = dc >= self.min_cmd
        stalled = moving.any() and bool(np.all(dm[moving] < self.frac[moving] * dc[moving]))
        self.n = self.n + 1 if stalled else 0
        return self.n >= self.sustain
