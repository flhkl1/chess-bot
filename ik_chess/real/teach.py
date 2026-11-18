"""Teach steps: turn hand-confirmed TCP positions (robot frame, m) into the `setup` entries of the config."""
from __future__ import annotations

import numpy as np


def setup_from_teach(points: dict) -> dict:
    """points: any of
         clock_white, clock_black : xyz over the White / Black button (m)
         tray_r0, tray_r1         : xyz over slots 0 and 1 of the RIGHT (+X) graveyard tray (slot 1 is next to slot 0 along x)
         tray_l0                  : xyz over slot 0 of the LEFT (-X) tray (checked for symmetry only)
       -> dict for Config.setup (clock_center, button_dx, tray_x0, tray_y0, tray_pitch)."""
    out, warn = {}, []
    if "clock_white" in points and "clock_black" in points:
        a, b = np.asarray(points["clock_white"], float)[:2], np.asarray(points["clock_black"], float)[:2]
        c = 0.5 * (a + b)
        out["clock_center"] = [round(float(c[0]), 4), round(float(c[1]), 4)]
        out["button_dx"] = round(float(abs(b[0] - a[0]) / 2), 4)
        if abs(a[1] - b[1]) > 0.004:
            warn.append("clock buttons differ in y by more than 4 mm: the clock is rotated; the planner assumes buttons along x")
        if b[0] < a[0]:
            warn.append("White button is on the +X side: the planner puts the White button at -X; turn the clock around")
    if "tray_r0" in points:
        p = np.asarray(points["tray_r0"], float)
        out["tray_x0"], out["tray_y0"] = round(float(abs(p[0])), 4), round(float(p[1]), 4)
        if p[0] < 0:
            warn.append("tray_r0 has x < 0: that is the LEFT tray")
        if "tray_r1" in points:
            out["tray_pitch"] = round(float(abs(np.asarray(points["tray_r1"], float)[0] - p[0])), 4)
    if "tray_l0" in points and "tray_r0" in points:
        if abs(abs(points["tray_l0"][0]) - abs(points["tray_r0"][0])) > 0.006:
            warn.append("left and right trays are not symmetric about x = 0 (the layout assumes they are)")
    out["_warnings"] = warn
    return out
