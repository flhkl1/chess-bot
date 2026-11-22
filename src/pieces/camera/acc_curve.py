"""Measured piece-reading accuracy vs camera elevation (the 2026-11-17 angle analysis, per-photo rows in results/pieces/camera/angle_rows.json).
hard = unseen real sets (Fenit + ChessQ); easy = ChessReD test + held-out videos (styles the model has seen).
curve(elev, group) -> (accuracy %, lo, hi): 95% bootstrap CI over photos, from photos within +-7.5 deg of `elev`, triangular weights."""
import json
from pathlib import Path

import numpy as np

ROWS = json.load(open(Path(__file__).resolve().parents[3] / "results/pieces/camera/angle_rows.json"))["rows"]
GROUPS = {"hard": ("Fenit", "ChessQ (15 sets)"), "easy": ("ChessReD test", "held-out videos")}


def offside(az):
    m = az % 90
    return min(m, 90 - m)


def _sel(group, elev, half=7.5):
    R = [r for r in ROWS if r["set"] in GROUPS[group] and abs(r["elev"] - elev) < half]
    w = np.array([1 - abs(r["elev"] - elev) / half for r in R])
    return R, w


def curve(elev, group="hard", n_boot=400, seed=0):
    """n_boot=0 skips the CI (lo, hi = nan)."""
    R, w = _sel(group, elev)
    if len(R) < 5:
        return (np.nan, np.nan, np.nan, len(R))
    ok = np.array([r["ok_pc"] for r in R], float)
    n = np.array([r["n_pc"] for r in R], float)
    est = 100 * (w * ok).sum() / (w * n).sum()
    if n_boot == 0:
        return (est, np.nan, np.nan, len(R))
    rng = np.random.default_rng(seed)
    b = []
    for _ in range(n_boot):
        i = rng.integers(0, len(R), len(R))
        b.append(100 * (w[i] * ok[i]).sum() / (w[i] * n[i]).sum())
    return est, np.percentile(b, 2.5), np.percentile(b, 97.5), len(R)


if __name__ == "__main__":
    for g in GROUPS:
        for e in range(20, 90, 5):
            print(g, e, [round(float(x), 1) for x in curve(e, g)])


_TAB = {}


def acc_at(elev, group="hard"):
    """Point estimate (0-1) of the measured accuracy at an elevation, linearly interpolated from a 1 deg table; clamped to the
    range with data (elevation 20-80 deg for 'hard', 20-62 for 'easy')."""
    if group not in _TAB:
        E = np.arange(15, 91)
        v = np.array([curve(e, group, n_boot=0)[0] for e in E], float)
        ok = ~np.isnan(v)
        _TAB[group] = (E[ok], v[ok] / 100.0)
    E, v = _TAB[group]
    return np.interp(elev, E, v)
