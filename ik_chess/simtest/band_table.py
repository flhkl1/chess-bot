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
    return all(d.get("slip_mm", 0.0) <= MAX_SLIP_MM and d.get("rot_max_deg", 0.0) <= MAX_ROT_DEG and (d.get("retreat_move_mm") or 0.0) <= MAX_RETREAT_MOVE_MM for d in (row.get("diag") or {}).values())


MAX_RETREAT_MOVE_MM = 1.0          # the retreat may not move the released piece more than this (same limit as tests/test_retreat_keeps_released_piece.py); a height that fails it is never picked, stable or best effort
PLAN_COST_FACTOR = 20.0          # a height whose planning needs more than this many times the median IK solves of its sweep is FLAGGED and never picked (kripner pawn 8 mm: 24k solves per pawn, about 200x the other heights, #217)
HOLD_MAX_SLIP_MM = 16.0          # best effort only where the piece drifts in the jaws by at most twice the 8 mm gate (the kripner pawn 8 mm row had 20.9 mm)
HOLD_MAX_ROT_DEG = 45.0          # a piece whose axis swung more than this in the jaws is not "held": no best effort at such a height (polyhaven knight 16 mm swung 91 deg and sank 1.4 mm into the board, test_board_penetration)
BEST_EFFORT_MARGIN_MM = 1.0          # a best-effort height must not sit next to a cliff: the swept heights within this distance count against it (the same 1 mm margin a stable window must keep from its edges)


def best_effort_index(per_height, holds, margin_mm=BEST_EFFORT_MARGIN_MM):
    """Index (into per_height) of the best-effort height among `holds`: the smallest WORST-CASE in-grasp tilt (then slip) over the height and every swept height within margin_mm of it; a neighbour that drops the
    piece at some heading (an X) makes the height unusable while any other height has none. Before this a lone best number won even one millimetre below a cliff (kripner and polyhaven pawn 14 mm, next to 15 mm with 22 deg and
    26 mm slip): the extended-arm twin missed the pawn at 14 mm (#217, test_twin)."""
    def score(k):
        h = per_height[k]["height_mm"]
        nb = [p for p in per_height if abs(p["height_mm"] - h) <= margin_mm + 1e-9]
        if any("X" in p["headings"] for p in nb):
            return (1, 0.0, 0.0)
        return (0, max(p["rot_deg"] for p in nb), max(p["slip_mm"] for p in nb))
    return min(holds, key=score)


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
                               neighbour_move_mm=max([d.get("neighbour_move_mm") or 0.0 for d in ds] + [0.0]),
                               retreat_move_mm=max([d.get("retreat_move_mm") or 0.0 for d in ds] + [0.0]), ik_solves=max([d.get("ik_solves", 0) for d in ds] + [0]), trial_s=max([d.get("trial_s", 0.0) for d in ds] + [0.0])))
    return _entry_from_rows(per_height, len(yaws), res.get("piece"), res.get("where"))


def plan_flag_rows(per_height):
    """Set p['plan_flag'] on every row: True when its planning cost (ik_solves) is over PLAN_COST_FACTOR x the median of the rows that have one. Rows without the count (older sweeps) are never flagged."""
    counts = sorted(p["ik_solves"] for p in per_height if p.get("ik_solves"))
    med = counts[len(counts) // 2] if counts else 0
    for p in per_height:
        p["plan_flag"] = bool(med and p.get("ik_solves", 0) > PLAN_COST_FACTOR * med)
    return per_height


def _entry_from_rows(per_height, n_yaws, piece, where):
    """The entry (window, or best effort, or none) from the per-height rows alone, so a later sweep of more heights can be folded in (refine_entry) without the raw results."""
    heights = [p["height_mm"] for p in per_height]
    plan_flag_rows(per_height)
    ok = [bool(p["clean"]) and not p["plan_flag"] for p in per_height]
    common = dict(n_yaws=n_yaws, piece=piece, where=where, swept_mm=[round(min(heights), 1), round(max(heights), 1)], per_height=per_height, limits=dict(max_slip_mm=MAX_SLIP_MM, max_rot_deg=MAX_ROT_DEG))
    run = widest_run(heights, ok)
    if run is None:
        # no height meets the stability gates at every reachable heading: report the BEST EFFORT (never a pass): among heights where every reachable heading still holds the piece physically (grasp, carry, release,
        # neighbours undisturbed), the one with the smallest worst-case in-grasp tilt (then slip) over itself and its 1 mm neighbours. Flagged, with the numbers, so the sim keeps a measured height instead of the old magic one.
        holds = [k for k, p in enumerate(per_height) if "X" not in p["headings"] and set(p["headings"]) - {"I"} and p["rot_deg"] <= HOLD_MAX_ROT_DEG and p["slip_mm"] <= HOLD_MAX_SLIP_MM and not p["plan_flag"] and p.get("retreat_move_mm", 0.0) <= MAX_RETREAT_MOVE_MM]
        if holds:
            k = best_effort_index(per_height, holds)
            ph = per_height[k]
            return dict(height_mm=round(heights[k], 2), lo_mm=None, hi_mm=None, width_mm=0.0, flagged=True, stable=False,
                        reason=f"no height meets the gates (in-grasp tilt <= {MAX_ROT_DEG} deg, slip <= {MAX_SLIP_MM} mm) at every reachable jaw heading; best effort: every reachable heading holds at this height, worst in-grasp tilt {ph['rot_deg']:.1f} deg, slip {ph['slip_mm']:.1f} mm",
                        **common)
        return dict(height_mm=None, lo_mm=None, hi_mm=None, width_mm=0.0, flagged=True, stable=False, reason="no swept height holds the piece at every reachable jaw heading", **common)
    lo, hi = run
    centre = 0.5 * (lo + hi)
    flagged = bool((hi - lo) < MIN_BAND_MM)
    reason = f"measured window {hi - lo:.1f} mm wide (< {MIN_BAND_MM} mm): piece too thin / jaw wedges; chosen = its centre" if flagged else ""
    return dict(height_mm=round(centre, 2), lo_mm=round(lo, 2), hi_mm=round(hi, 2), width_mm=round(hi - lo, 2), flagged=flagged, stable=True, reason=reason, **common)


def refine_entry(entry, res):
    """Fold a finer sweep (band.py result at more TCP heights of the same set, type and position) into an existing entry: its rows are pooled with the entry's per-height rows (a repeated height keeps the PESSIMISTIC
    row: a failed heading or the larger tilt), then the window or best effort is chosen again from the pooled rows."""
    new = entry_from_result(res)["per_height"]
    pooled = {p["height_mm"]: p for p in entry["per_height"]}
    for p in new:
        old = pooled.get(p["height_mm"])
        pooled[p["height_mm"]] = p if old is None or ("X" in p["headings"], p["rot_deg"]) >= ("X" in old["headings"], old["rot_deg"]) else old
    rows = [pooled[h] for h in sorted(pooled)]
    return _entry_from_rows(rows, entry["n_yaws"], entry.get("piece"), entry.get("where"))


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
    if a and a[0] in ("--refine", "--reselect"):
        return _refine_main(a)
    out = Path(a[0])
    table = json.loads(out.read_text()) if out.exists() else {}
    groups = {}
    for f in a[1:]:
        r = json.loads(Path(f).read_text())
        groups.setdefault((r["set"], r["type"], r.get("where"), r.get("arm"), r.get("mu")), []).append(r)
    for rs in groups.values():
        res = merge_results(rs) if len(rs) > 1 else rs[0]
        e = entry_from_result(res)
        _annotate(e, res["set"], res["type"])
        key = table_key(res["set"], res.get("mu"))
        cur = table.setdefault(key, {}).get(res["type"])
        if cur is not None and cur.get("height_mm") is not None and e["height_mm"] is not None and (cur["width_mm"] or 0) <= (e["width_mm"] or 0):
            continue          # sweeps of the same type at other positions (centre / edge): keep the NARROWER window, the conservative one
        table[key][res["type"]] = e
    table["_definitions"] = DEFINITIONS
    out.write_text(json.dumps(table, indent=1, sort_keys=True))
    secs = {k: v for k, v in table.items() if not k.startswith("_")}
    print(f"{out}: {sum(len(v) for v in secs.values())} entries, {sum(1 for v in secs.values() for e in v.values() if e['flagged'])} flagged")


def _refine_main(a):
    """--refine OUT.json result.json ...: fold finer sweeps into the existing entries (refine_entry); --reselect OUT.json: choose every entry again from its stored per-height rows (after a change of the selection rule)."""
    out = Path(a[1])
    table = json.loads(out.read_text())
    for f in ([] if a[0] == "--reselect" else a[2:]):
        r = json.loads(Path(f).read_text())
        sec = table[table_key(r["set"], r.get("mu"))]
        sec[r["type"]] = _annotate(refine_entry(sec[r["type"]], r), r["set"], r["type"])
    if a[0] == "--reselect":
        for k, sec in table.items():
            for typ in ([] if k.startswith("_") else sec):
                e = sec[typ]
                sec[typ] = _annotate(_entry_from_rows(e["per_height"], e["n_yaws"], e.get("piece"), e.get("where")), k.split("@")[0], typ)
    table["_definitions"] = DEFINITIONS
    out.write_text(json.dumps(table, indent=1, sort_keys=True))
    print(f"{out}: refined")


def _annotate(e, pset, typ):
    """slope_flat, sim_only_candidate and needs_robot of an entry with a height (they depend on the height)."""
    if e["height_mm"] is not None:
        e["slope_flat"] = slope_flat(pset, typ, e["height_mm"])
        if e["slope_flat"] is False and not e["flagged"]:          # a measured window on a profile slope of 8 deg or more is listed explicitly, never silent (test_grasp_height_core)
            e["flagged"] = True
            e["reason"] = "pad contact on a profile slope >= 8 deg; the sweep measured a holding window there anyway (the sim jaw grips where the straight-pad model says it should not)"
        e["sim_only_candidate"] = needs_real_check(pset, typ, e["height_mm"])
        if e["sim_only_candidate"]:
            e["needs_robot"] = "pad on the crown/ball head: needs a real-piece check by the user before any real-arm use (docs/NOV21.md lesson 17)"
    return e


if __name__ == "__main__":
    main()
