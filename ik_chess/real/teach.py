"""Teach steps: turn hand-confirmed TCP positions (robot frame, m) into the `setup` entries of the config."""
from __future__ import annotations

import numpy as np


def setup_from_teach(points: dict, square=0.0309, border=0.0235, board_center_y=None) -> dict:
    """points: any of
         clock_white, clock_black : xyz over the White / Black button (m, robot frame)
         tray_r0, tray_r1         : xyz over slots 0 and 1 of the RIGHT (+X) graveyard tray (slot 1 is the next one)
         tray_l0                  : xyz over slot 0 of the LEFT (-X) tray (checked for symmetry only)
       -> dict for Config.setup: clock_center, clock_yaw_deg, button_dx, tray_gap, tray_pitch (+ `_warnings`).
       The planner derives tray rows from the board's near edge, so only the gap to the board and the pitch are taught."""
    out, warn = {}, []
    if "clock_white" in points and "clock_black" in points:
        a, b = np.asarray(points["clock_white"], float)[:2], np.asarray(points["clock_black"], float)[:2]
        c, d = 0.5 * (a + b), b - a
        out["clock_center"] = [round(float(c[0]), 4), round(float(c[1]), 4)]
        out["button_dx"] = round(float(np.linalg.norm(d) / 2), 4)
        out["clock_yaw_deg"] = round(float(np.degrees(np.arctan2(d[1], d[0]))), 2)    # long axis runs White -> Black button
    if "tray_r0" in points:
        p = np.asarray(points["tray_r0"], float)
        if p[0] < 0:
            warn.append("tray_r0 has x < 0: that is the LEFT tray")
        pitch = None
        if "tray_r1" in points:
            pitch = float(np.linalg.norm(np.asarray(points["tray_r1"], float)[:2] - p[:2]))
            out["tray_pitch"] = round(pitch, 4)
        # slot 0 centre x = 4 s + border + gap + pitch / 2 (planner geometry)
        pitch = pitch or 1.1 * square
        gap = abs(p[0]) - 4 * square - border - 0.5 * pitch
        out["tray_gap"] = round(float(gap), 4)
        if gap < 0.002:
            warn.append(f"tray gap {gap*1000:.1f} mm: the tray would touch the board slab; move it away")
        if board_center_y is not None and abs(p[1] - (board_center_y - 4 * square + 0.5 * pitch)) > 0.006:
            warn.append("the tray's near row is not level with the board's near edge (planner assumes it is); "
                        "the planner will aim at the nominal slot positions")
    if "tray_l0" in points and "tray_r0" in points:
        if abs(abs(points["tray_l0"][0]) - abs(points["tray_r0"][0])) > 0.006:
            warn.append("left and right trays are not symmetric about x = 0 (the layout assumes they are)")
    out["_warnings"] = warn
    return out
