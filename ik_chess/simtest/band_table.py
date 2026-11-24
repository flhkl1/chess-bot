"""Build the measured sim grasp-height table (assets/sim_grasp_heights.json) from band sweep results (simtest/band.py JSON files).

    python -m simtest.band_table OUT_TABLE.json result1.json result2.json ...    (merges into OUT_TABLE.json if it exists)

For each (set, type): the WIDEST contiguous run of TCP heights at which grasp, lift/carry and release succeed in BOTH directions at EVERY swept yaw; the entry is that run's centre. A run narrower than 4 mm is FLAGGED
(never dropped, never widened) with the cause. `slope_flat` says whether the 8 deg pad-slope rule agrees with the measured height (it does not for pieces the sim jaw wedges on a slope)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

MIN_BAND_MM = 4.0
# Carry-stability limits, fixed BEFORE the full sweeps ran (justification, not tuned to the table):
MAX_SLIP_MM = 8.0          # the piece may drift this far in the jaws between the close and the release: under the diameter of the smallest piece's gripped part (pawn head/neck 8-11 mm), beyond which it is no longer held between the pads. Two smoke cases: good hold 3 mm, bad hold 21 mm
MAX_CARRY_TILT_DEG = 15.0  # the piece may lean this far at worst while carried: the planner's OWN grasp tilt limit (Motion max_tilt = 15 deg), and 3x the 5 deg 'resting upright' limit it is checked against at the end. Smoke: good holds 4-8 deg, a bad one 28 deg
SLOPE_LIMIT_DEG = 8.0


def widest_run(heights_mm, ok):
    """-> (lo, hi) of the widest contiguous all-ok run of the (sorted) heights, or None. Width = hi - lo (a single clean height has width 0); ties: the run nearest the middle of the swept window."""
    h = np.asarray(heights_mm, float)
    ok = np.asarray(ok, bool)
    runs, i = [], 0
    while i < len(h):
        if ok[i]:
            j = i
            while j + 1 < len(h) and ok[j + 1]:
                j += 1
            runs.append((h[i], h[j]))
            i = j + 1
        else:
            i += 1
    if not runs:
        return None
    mid = 0.5 * (h[0] + h[-1])
    return max(runs, key=lambda r: (r[1] - r[0], -abs(0.5 * (r[0] + r[1]) - mid)))


MAX_LIFT_TILT_DEG = 10.0   # tilt right after the LIFT: below the 15 deg carry limit so a hold that is already 12.5 deg before any carry motion (carriage-sw's knight, which let go after about 4 s) is rejected; fixed before the table
# The slip RATE at the end of the carry is REPORTED per height but does NOT gate: carriage-sw showed the creep that let a knight go is the IK_NOSLIP=0 contact-creep artifact (#260; the same grasp at IK_NOSLIP=5 held 0.0 mm for 19 s), and the sweeps run at IK_NOSLIP=0.


def row_stable(row):
    """A clean row is STABLE when, in both directions, the piece slipped at most MAX_SLIP_MM in the jaws and leaned at most MAX_CARRY_TILT_DEG while carried. Rows without diagnostics count as stable."""
    return all(d.get("slip_mm", 0.0) <= MAX_SLIP_MM and d.get("tilt_max", 0.0) <= MAX_CARRY_TILT_DEG and (d.get("tilt_lift") or 0.0) <= MAX_LIFT_TILT_DEG
               for d in (row.get("diag") or {}).values())


def entry_from_result(res):
    """One band.py result dict -> table entry (or a 'no band' entry)."""
    yaws = list(res["per_yaw"])
    n = len(res["per_yaw"][yaws[0]])
    heights = [res["per_yaw"][yaws[0]][k]["height_mm"] for k in range(n)]
    ok = [all(res["per_yaw"][y][k]["ok"] and row_stable(res["per_yaw"][y][k]) for y in yaws) for k in range(n)]
    run = widest_run(heights, ok)
    if run is None:
        return dict(height_mm=None, lo_mm=None, hi_mm=None, width_mm=0.0, flagged=True, reason="no height in the swept window grasps, lifts and releases at every yaw", n_yaws=len(yaws), piece=res.get("piece"), where=res.get("where"))
    lo, hi = run
    centre = 0.5 * (lo + hi)
    per_height = []          # slip and tilt per swept height (worst over yaws and directions): the table shows margins, not just pass/fail
    for k in range(n):
        ds = [d for y in yaws for d in (res["per_yaw"][y][k].get("diag") or {}).values()]
        per_height.append(dict(height_mm=round(heights[k], 2), clean=bool(ok[k]), slip_mm=max([d.get("slip_mm", 0.0) for d in ds] + [0.0]), tilt_lift_deg=max([d.get("tilt_lift") or 0.0 for d in ds] + [0.0]), slip_rate_mm_s=max([d.get("slip_rate_mm_s", 0.0) for d in ds] + [0.0]), tilt_max_deg=max([d.get("tilt_max", 0.0) for d in ds] + [0.0]),
                               neighbour_move_mm=max([d.get("neighbour_move_mm") or 0.0 for d in ds] + [0.0])))
    flagged = bool((hi - lo) < MIN_BAND_MM)
    reason = f"measured window {hi - lo:.1f} mm wide (< {MIN_BAND_MM} mm): piece too thin / jaw wedges; chosen = its centre" if flagged else ""
    return dict(height_mm=round(centre, 2), lo_mm=round(lo, 2), hi_mm=round(hi, 2), width_mm=round(hi - lo, 2), flagged=flagged, reason=reason, n_yaws=len(yaws), piece=res.get("piece"), where=res.get("where"),
                swept_mm=[round(min(heights), 1), round(max(heights), 1)], per_height=per_height, limits=dict(max_slip_mm=MAX_SLIP_MM, max_carry_tilt_deg=MAX_CARRY_TILT_DEG))


def merge_results(results):
    """Several sweeps of the SAME (set, type, position) at different TCP height ranges (absolute sweeps of different bands) -> one result: rows pooled per yaw name, sorted by height, a repeated height keeps the
    pessimistic row (clean only if clean in every copy)."""
    out = dict(results[0])
    per = {}
    for r in results:
        for y, rows in r["per_yaw"].items():
            d = per.setdefault(y, {})
            for row in rows:
                k = round(row["height_mm"], 2)
                d[k] = dict(row, ok=bool(row["ok"]) and bool(d.get(k, row)["ok"]))
    out["per_yaw"] = {y: [d[k] for k in sorted(d)] for y, d in per.items()}
    out["merged_n"] = len(results)
    return out


def slope_flat(pset, typ, height_mm):
    from ik_chess.grasp_height import overlap_slope, profile_samples, segment_slopes
    pts, _ = profile_samples(pset, typ, "sim")
    h = height_mm / 1000.0
    return bool(overlap_slope(segment_slopes(pts), h - 0.002, h + 0.002) < SLOPE_LIMIT_DEG)


def main(argv=None):
    a = sys.argv[1:] if argv is None else argv
    out = Path(a[0])
    table = json.loads(out.read_text()) if out.exists() else {}
    groups = {}
    for f in a[1:]:
        r = json.loads(Path(f).read_text())
        groups.setdefault((r["set"], r["type"], r.get("where")), []).append(r)
    for rs in groups.values():
        res = merge_results(rs) if len(rs) > 1 else rs[0]
        e = entry_from_result(res)
        if e["height_mm"] is not None:
            e["slope_flat"] = slope_flat(res["set"], res["type"], e["height_mm"])
        cur = table.setdefault(res["set"], {}).get(res["type"])
        if cur is not None and cur.get("height_mm") is not None and e["height_mm"] is not None and (cur["width_mm"] or 0) <= (e["width_mm"] or 0):
            continue          # sweeps of the same type at other positions (centre / edge): keep the NARROWER window, the conservative one
        table[res["set"]][res["type"]] = e
    out.write_text(json.dumps(table, indent=1, sort_keys=True))
    print(f"{out}: {sum(len(v) for v in table.values())} entries, {sum(1 for v in table.values() for e in v.values() if e['flagged'])} flagged")


if __name__ == "__main__":
    main()
