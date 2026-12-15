#!/usr/bin/env python3
"""Fit the table plane from a `run.py probe` run (probes.json) and compare it with the twin's two table models (2026-12-03, long arm).

The board touches give the probe's own offset (the tip below the TCP, the arm's height error at the board): measured board surface minus
the board model. The table touches, corrected by that offset, give the real table plane z = z0 + sx (x - cx) + sy (y - cy) in the arm (real)
frame, against (a) the twin's table: `table_top` carried along the board plane's tilt (Session.table_z), (b) `table_top` level in the arm frame.

  scripts/long_arm/ik_py.sh scripts/long_arm/probe_fit.py runs/<probe run>
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
from real import paths  # noqa: E402,F401
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402


def main(argv=None):
    run = Path((argv or sys.argv[1:])[0])
    cfg = Config.load(str(ROOT / "calib" / "ik_real_long.json"))
    tw = Twin(cfg, load_model(cfg.board_model))
    L = tw.L
    sl = tw.plane_slope()
    pr = json.loads((run / "probes.json").read_text())
    board, table = [], []
    for p in pr:
        if p.get("z_tcp") is None:
            print(f"  {p.get('spot')}: no contact ({p.get('why')})")
            continue
        xy = np.asarray(p["xy_mm"], float) / 1000.0
        tip = float(p["z_tip"])
        if ":" in str(p.get("spot")):
            tilted = float(L.table_top + (0.0 if sl is None else sl[0] * (xy[0] - sl[2]) + sl[1] * (xy[1] - sl[3])))
            table.append((p["spot"], xy, tip, tilted, float(L.table_top)))
        else:
            model = float(tw.from_scene(np.r_[xy, L.top_at(xy)])[2])
            board.append((p["spot"], xy, tip, model))
    off = 0.0
    if board:
        d = np.array([b[2] - b[3] for b in board])
        off = float(d.mean())
        for b, dd in zip(board, d):
            print(f"  board {b[0]:4s} ({b[1][0] * 1000:6.1f}, {b[1][1] * 1000:6.1f}): touched {b[2] * 1000:6.2f} mm, model {b[3] * 1000:6.2f}  -> {dd * 1000:+.2f}")
        print(f"  probe offset (touched - board model), mean of {len(d)}: {off * 1000:+.2f} mm (spread {np.ptp(d) * 1000:.2f})")
    for t in table:
        z = t[2] - off
        print(f"  table {t[0]:>9s}: surface {z * 1000:6.2f} mm (offset removed) | tilted model {t[3] * 1000:6.2f} ({(z - t[3]) * 1000:+.2f}) | level {t[4] * 1000:6.2f} ({(z - t[4]) * 1000:+.2f})")
    if len(table) >= 3:
        A = np.array([[1.0, t[1][0], t[1][1]] for t in table])
        z = np.array([t[2] - off for t in table])
        c, *_ = np.linalg.lstsq(A, z, rcond=None)
        res = z - A @ c
        print(f"  table plane (arm frame): z = {c[0] * 1000:.2f} mm + {c[1]:+.4f} x + {c[2]:+.4f} y   (residual rms {np.sqrt((res ** 2).mean()) * 1000:.2f} mm)")
        if sl is not None:
            print(f"  board plane slope: {sl[0]:+.4f} x, {sl[1]:+.4f} y")


if __name__ == "__main__":
    main()
