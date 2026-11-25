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
CROWN_FRAC = 0.65          # a pad centre above this fraction of the piece's height is on the crown / ball head
# HOLD QUALITY = the change in the piece's pose RELATIVE TO THE GRIPPER since the jaws closed, measured per tick while held (never the planner's approach tilt):
#   slip     = drift (mm) of the piece position relative to the TCP, in the gripper frame (simtest.band.held_offset)
#   tilt     = angle (deg) the piece's VERTICAL AXIS has swung in the gripper frame (simtest.band.in_grasp_rotation_deg; the field is called rot_max_deg). Spin about the piece's own axis is invisible to it.
#   spin     = rotation (deg) about the piece's own vertical axis in the gripper (simtest.band.in_grasp_spin_deg, spin_max_deg): REPORTED, never gating (harmless for symmetric pieces; only a knight's facing cares)
# Limits, fixed BEFORE the full sweeps ran (justification, not tuned to the table):
MAX_SLIP_MM = 8.0          # under the diameter of the smallest piece's gripped part (pawn head/neck 8-11 mm), beyond which it is no longer held between the pads. Two smoke cases: good hold 3 mm, bad hold 21 mm
MAX_ROT_DEG = 5.0          # the trial's own end check lets a released piece stand at most 5 deg from vertical; a piece that turned more than that in the jaws cannot be relied on to land upright
# REPORTED per height, NOT gating: world tilt of the piece (max during the carry and right after the lift: it includes the planner's approach tilt, up to 15 deg, and matters for how the piece lands) and the slip
# RATE at the end of the carry (IK_NOSLIP=0 contact-creep artifact, #260: carriage-sw's knight held 0.0 mm for 19 s at IK_NOSLIP=5).
DEFINITIONS = dict(
    hold_quality="change of the piece pose relative to the gripper since the jaws closed (in-grasp translation and rotation), per tick while held",
    slip_mm="max drift of the piece position relative to the TCP, in the gripper frame", rot_deg="max angle the piece's vertical axis swung in the gripper frame (in-grasp TILT; spin about its own axis excluded)", spin_deg="max spin about the piece's own vertical axis in the gripper frame, reported only",
    gating=dict(max_slip_mm=MAX_SLIP_MM, max_rot_deg=MAX_ROT_DEG), reported_only="tilt_max_deg / tilt_lift_deg (world tilt of the piece, includes the approach tilt), slip_rate_mm_s (noslip-0 creep, #260), neighbour_move_mm (gates at 2 mm in band.py)",
    sim_only_candidate=f"true when the pad centre is above {CROWN_FRAC} of the piece height (crown / ball head): a sim-only candidate, needs a real-piece check (needs-robot); the real arm never reads this table",
    needs_robot_calibration="at robot bring-up, photograph or film the team's measured pawn held at TCP 17.5 mm from the side at two jaw headings, to measure the REAL in-grasp tilt and calibrate either the sim (contact/squeeze model: noslip, extra squeeze 0.05 rad vs the real contact + 1 deg; #260, #253) or the 5 deg tilt gate. The real logs (runs/20261121_181755) carry no piece pose. Until then the gate is as stated and the raw per-height tilt/slip/spin are in each entry",
    anchor_rerun="re-run the real-anchor cells (measured pawn, stock arm, TCP 17.5, mu 0.8 and 0.3) once sim-tests' squeeze-limited sim (contact + 1 deg) exists",
    window="widest contiguous run of TCP heights, clean (grasp, carry, release, neighbours undisturbed) AND stable at every swept yaw in both directions; narrower than 4 mm is flagged, never widened")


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




def row_stable(row):
    """A clean row is STABLE when, in both directions, the piece's in-grasp slip is at most MAX_SLIP_MM and its in-grasp rotation at most MAX_ROT_DEG. Rows without diagnostics count as stable."""
    return all(d.get("slip_mm", 0.0) <= MAX_SLIP_MM and d.get("rot_max_deg", 0.0) <= MAX_ROT_DEG for d in (row.get("diag") or {}).values())


def entry_from_result(res):
    """One band.py result dict -> table entry (or a 'no band' entry)."""
    yaws = list(res["per_yaw"])
    n = len(res["per_yaw"][yaws[0]])
    heights = [res["per_yaw"][yaws[0]][k]["height_mm"] for k in range(n)]
    def _cell_ok(row):
        return (row["ok"] and row_stable(row)) or bool(row.get("infeasible"))          # an infeasible heading (planner finds no collision-free pose) is neither a pass nor a fail of the grip
    ok = [all(_cell_ok(res["per_yaw"][y][k]) for y in yaws) and any(not res["per_yaw"][y][k].get("infeasible") for y in yaws) for k in range(n)]
    per_height = []          # slip and tilt per swept height (worst over yaws and directions): the table shows margins, not just pass/fail
    for k in range(n):
        ds = [d for y in yaws for d in (res["per_yaw"][y][k].get("diag") or {}).values()]
        cells = "".join("I" if res["per_yaw"][y][k].get("infeasible") else ("o" if res["per_yaw"][y][k]["ok"] else "X") for y in yaws)          # per heading: o clean, X failed, I no reachable pose
        per_height.append(dict(height_mm=round(heights[k], 2), clean=bool(ok[k]), headings=cells, slip_mm=max([d.get("slip_mm", 0.0) for d in ds] + [0.0]), rot_deg=max([d.get("rot_max_deg", 0.0) for d in ds] + [0.0]), place_err_mm=max([d.get("place_err_mm") or 0.0 for d in ds] + [0.0]), place_err_mean_mm=(round(sum(d.get("place_err_mm") for d in ds if d.get("place_err_mm") is not None) / max(1, sum(1 for d in ds if d.get("place_err_mm") is not None)), 1)), spin_deg=max([d.get("spin_max_deg", 0.0) for d in ds] + [0.0]), tilt_lift_deg=max([d.get("tilt_lift") or 0.0 for d in ds] + [0.0]), slip_rate_mm_s=max([d.get("slip_rate_mm_s", 0.0) for d in ds] + [0.0]), tilt_max_deg=max([d.get("tilt_max", 0.0) for d in ds] + [0.0]),
                               neighbour_move_mm=max([d.get("neighbour_move_mm") or 0.0 for d in ds] + [0.0])))
    run = widest_run(heights, ok)
    if run is None:
        # no height meets the stability gates at every reachable heading: report the BEST EFFORT (never a pass): among heights where every reachable heading still holds the piece physically (grasp, carry, release,
        # neighbours undisturbed), the one with the smallest worst-case in-grasp tilt (then slip). Flagged, with the numbers, so the sim keeps a measured height instead of the old magic one.
        holds = [k for k in range(n) if all((res["per_yaw"][y][k]["ok"] or res["per_yaw"][y][k].get("infeasible")) for y in yaws) and any(not res["per_yaw"][y][k].get("infeasible") for y in yaws)]
        if holds:
            k = min(holds, key=lambda k: (per_height[k]["rot_deg"], per_height[k]["slip_mm"]))
            ph = per_height[k]
            return dict(height_mm=round(heights[k], 2), lo_mm=None, hi_mm=None, width_mm=0.0, flagged=True, stable=False,
                        reason=f"no height meets the gates (in-grasp tilt <= {MAX_ROT_DEG} deg, slip <= {MAX_SLIP_MM} mm) at every reachable jaw heading; best effort: every reachable heading holds at this height, worst in-grasp tilt {ph['rot_deg']:.1f} deg, slip {ph['slip_mm']:.1f} mm",
                        n_yaws=len(yaws), piece=res.get("piece"), where=res.get("where"), swept_mm=[round(min(heights), 1), round(max(heights), 1)], per_height=per_height, limits=dict(max_slip_mm=MAX_SLIP_MM, max_rot_deg=MAX_ROT_DEG))
        return dict(height_mm=None, lo_mm=None, hi_mm=None, width_mm=0.0, flagged=True, stable=False, reason="no swept height holds the piece at every reachable jaw heading", n_yaws=len(yaws), piece=res.get("piece"), where=res.get("where"),
                    swept_mm=[round(min(heights), 1), round(max(heights), 1)], per_height=per_height, limits=dict(max_slip_mm=MAX_SLIP_MM, max_rot_deg=MAX_ROT_DEG))
    lo, hi = run
    centre = 0.5 * (lo + hi)
    flagged = bool((hi - lo) < MIN_BAND_MM)
    reason = f"measured window {hi - lo:.1f} mm wide (< {MIN_BAND_MM} mm): piece too thin / jaw wedges; chosen = its centre" if flagged else ""
    return dict(height_mm=round(centre, 2), lo_mm=round(lo, 2), hi_mm=round(hi, 2), width_mm=round(hi - lo, 2), flagged=flagged, stable=True, reason=reason, n_yaws=len(yaws), piece=res.get("piece"), where=res.get("where"),
                swept_mm=[round(min(heights), 1), round(max(heights), 1)], per_height=per_height, limits=dict(max_slip_mm=MAX_SLIP_MM, max_rot_deg=MAX_ROT_DEG))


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




def _registered(pset):
    """The PIECE_SETS name of a table set: 'measured' is the team's measured profiles (calib/piece_profiles.json), registered at its absolute size under a hashed name."""
    if pset != "measured":
        return pset
    from ik_chess.geometry import register_piece_profiles
    return register_piece_profiles(str(Path(__file__).resolve().parents[2] / "calib" / "piece_profiles.json"))


def needs_real_check(pset, typ, height_mm):
    """A grip whose pad (TCP minus the measured 6 mm pad offset) sits on the crown or ball head is a SIM-ONLY candidate: the sim's rounded head is a smooth lathe, the real one is not ('a rounded crown is not a grip',
    docs/NOV21.md lesson 17). It needs a real-piece check by the user (needs-robot) before it could ever be a default of the real arm; this table never reaches the real runner."""
    from ik_chess.geometry import PIECE_SETS
    from ik_chess.grasp_band import PAD_DZ_MM
    h_mm = 1000.0 * PIECE_SETS[_registered(pset)][typ]["h"]
    return bool((height_mm - PAD_DZ_MM) >= CROWN_FRAC * h_mm)


def slope_flat(pset, typ, height_mm):
    from ik_chess.grasp_height import overlap_slope, profile_samples, segment_slopes
    pts, _ = profile_samples(_registered(pset), typ, "sim")
    h = height_mm / 1000.0
    return bool(overlap_slope(segment_slopes(pts), h - 0.002, h + 0.002) < SLOPE_LIMIT_DEG)


def table_key(pset, mu):
    """Table section of a (set, pad friction): the bare-PLA default mu 0.3 keeps the set name; other mu get 'set@mu0.8'. Shared with grasp_height.sim_overrides."""
    from ik_chess.grasp_height import table_key as _k
    return _k(pset, mu)


def main(argv=None):
    a = sys.argv[1:] if argv is None else argv
    out = Path(a[0])
    table = json.loads(out.read_text()) if out.exists() else {}
    groups = {}
    for f in a[1:]:
        r = json.loads(Path(f).read_text())
        groups.setdefault((r["set"], r["type"], r.get("where"), r.get("arm"), r.get("mu")), []).append(r)
    for rs in groups.values():
        res = merge_results(rs) if len(rs) > 1 else rs[0]
        e = entry_from_result(res)
        if e["height_mm"] is not None:
            e["slope_flat"] = slope_flat(res["set"], res["type"], e["height_mm"])
            e["sim_only_candidate"] = needs_real_check(res["set"], res["type"], e["height_mm"])
            if e["sim_only_candidate"]:
                e["needs_robot"] = "pad on the crown/ball head: needs a real-piece check by the user before any real-arm use (docs/NOV21.md lesson 17)"
        key = table_key(res["set"], res.get("mu"))
        cur = table.setdefault(key, {}).get(res["type"])
        if cur is not None and cur.get("height_mm") is not None and e["height_mm"] is not None and (cur["width_mm"] or 0) <= (e["width_mm"] or 0):
            continue          # sweeps of the same type at other positions (centre / edge): keep the NARROWER window, the conservative one
        table[key][res["type"]] = e
    table["_definitions"] = DEFINITIONS
    out.write_text(json.dumps(table, indent=1, sort_keys=True))
    secs = {k: v for k, v in table.items() if not k.startswith("_")}
    print(f"{out}: {sum(len(v) for v in secs.values())} entries, {sum(1 for v in secs.values() for e in v.values() if e['flagged'])} flagged")


if __name__ == "__main__":
    main()
