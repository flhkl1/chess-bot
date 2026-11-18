#!/usr/bin/env python3
"""Options to make 57 mm squares fully workable ("W": grasp pawn+king on all 64 squares, carry a pawn over a king, tray + clock).

  python options57.py --out results/arm_57mm

Reuses src/robot/arms/reach.py's criteria with maps from chain.py. Base placement is the mid-side family (symmetric optimum found in
results/arm_choice); d = distance pan axis -> playing area, scanned in 2 mm steps; the size search steps 1 mm.
Board height: `delta` = board (and tray/clock) raised by delta mm relative to the base plane (delta < 0 = base on a riser).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arms"))
import kin  # noqa: E402
kin.Z0_MM = -300
import reach  # noqa: E402
import chain  # noqa: E402

reach.TAUS = [2, 15, 30, 45, 60]
BASE_ZB, BASE_ZTRAY, BASE_DMIN = 23.5, 70.0, 60.0
_cache = {}


def maps_for(cfg: chain.Cfg):
    key = cfg
    if key not in _cache:
        step = 1.0 if cfg.xlink > 0 else 0.5
        _cache[key] = {t: chain.reach_map(cfg, t, step_deg=step) for t in reach.TAUS}
    reach._MAPS[cfg.name] = _cache[key]
    return cfg.name


def set_env(delta=0.0, dmin=BASE_DMIN):
    reach.ZB = BASE_ZB + delta; reach.Z_TRAY = BASE_ZTRAY + delta; reach.D_MIN = dmin


def best_at(cfg, s, delta=0.0, dmin=BASE_DMIN, kind="W", tau=30):
    """Does any mid-side base distance d work for square size s? returns (ok, d_window)."""
    name = maps_for(cfg); set_env(delta, dmin)
    ds = np.arange(dmin, 420, 2.0)
    pos = reach.family_positions(s, "behind", ds)
    e = reach.evaluate(name, s, pos)
    m = e[f"{kind}{tau}"] & (np.ones_like(e["free"]) if dmin < 0 else e["free"])
    return bool(m.any()), ([float(ds[m].min()), float(ds[m].max())] if m.any() else None)


def smax(cfg, tau=30, kind="W", delta=0.0, dmin=BASE_DMIN, hi=80, lo=28):
    for s in np.arange(hi, lo, -1.0):
        ok, win = best_at(cfg, s, delta, dmin, kind, tau)
        if ok:
            return float(s)
    return 0.0


def min_tilt(cfg, s=57.0, kind="W", delta=0.0, dmin=BASE_DMIN):
    for t in reach.TAUS:
        if best_at(cfg, s, delta, dmin, kind, t)[0]:
            return t
    return None


def row(label, cfg, delta=0.0, dmin=BASE_DMIN, **extra):
    r = dict(label=label, cfg=cfg.name, delta=delta, dmin=dmin, **extra)
    for tau in (15, 30, 45):
        r[f"smax_W{tau}"] = smax(cfg, tau, "W", delta, dmin)
    r["min_tilt_57"] = min_tilt(cfg, 57.0, "W", delta, dmin)
    r["min_tilt_57_grasp_only"] = min_tilt(cfg, 57.0, "G", delta, dmin) if False else None
    ok, win = best_at(cfg, 57.0, delta, dmin, "W", r["min_tilt_57"] or 60)
    r["d_window_57"] = win
    print(label, {k: r[k] for k in ("smax_W15", "smax_W30", "smax_W45", "min_tilt_57")}, flush=True)
    return r


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    R = []
    ext = chain.Cfg("extended", du=0.05, df=0.05)
    stock = chain.Cfg("stock")
    R.append(row("baseline stock", stock)); R.append(row("baseline extended (+50/+50)", ext))
    # (a) longer links: extra E mm beyond the extended arm, forearm only or split
    for E in (25, 50, 75, 100, 150, 200):
        R.append(row(f"a: extended + {E} mm forearm", chain.Cfg(f"a_f{E}", du=0.05, df=0.05 + E / 1000), group="a", E=E, where="forearm"))
        R.append(row(f"a: extended + {E} mm split", chain.Cfg(f"a_s{E}", du=0.05 + E / 2000, df=0.05 + E / 2000), group="a", E=E, where="split"))
    # (c) extra pitch joint + link
    for L in (50, 100, 150, 200):
        R.append(row(f"c: extended + joint & {L} mm link", chain.Cfg(f"c_e{L}", du=0.05, df=0.05, xlink=L / 1000), group="c", L=L, base="extended"))
        R.append(row(f"c: stock + joint & {L} mm link", chain.Cfg(f"c_s{L}", xlink=L / 1000), group="c", L=L, base="stock"))
    # (d) board height / base riser (extended arm)
    for d in (-150, -100, -50, 50, 100, 150, 200):
        R.append(row(f"d1: extended, board raised {d:+d} mm", ext, delta=float(d), group="d1"))
    for dm in (40, 20, 0, -40, -80):
        R.append(row(f"d2: extended on a 130 mm riser, pan axis {dm} mm from the board edge", ext, delta=-130.0, dmin=float(dm), group="d2"))
    # (e) tool extension
    for dt in (40, 80, 120, 160):
        R.append(row(f"e: extended + {dt} mm tool extension", chain.Cfg(f"e{dt}", du=0.05, df=0.05, dtool=dt / 1000), group="e", dtool=dt))
    (out / "options.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
