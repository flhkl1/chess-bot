"""The calibration's last gate (scripts/long_arm/calibrate.sh): the GAME loop's own wrist looks (yuan-closed-loop run_real.py check)
must find the board at nearly every hover, and see the jaw where forward kinematics puts it.

  python scripts/long_arm/calib_loopcheck.py SESSION_DIR      -> gates into SESSION_DIR/status.json + report.md; exit 1 on a FAIL
Reads SESSION_DIR/loopcheck/check.json (rows: ok = a board pose, side_mm = |vision - FK| sideways at the TCP)."""
import json
import sys
import time
from pathlib import Path

import numpy as np

LIMITS = {"pose_rate": 0.8, "side_median_mm": 4.0, "side_worst_mm": 8.0}


def gate(name, value, limit, ok, unit="", note=""):
    return dict(name=name, status="PASS" if ok else "FAIL", value=value, limit=limit, unit=unit, note=note)


def main(s):
    s = Path(s)
    p = s / "loopcheck" / "check.json"
    if not p.exists():
        gates = [gate("loop check ran", "no check.json", "present", False, note="the game loop's check did not finish (see loopcheck.log)")]
    else:
        d = json.loads(p.read_text())
        rows = d.get("rows", [])
        ok = [r for r in rows if r.get("ok")]
        rate = len(ok) / max(len(rows), 1)
        gates = [gate("game-loop hovers with a board pose", f"{len(ok)} of {len(rows)}", f">= {LIMITS['pose_rate']:.0%}",
                      rate >= LIMITS["pose_rate"], note="the loop's look must find the board, or every pick stops ('no board pose')")]
        if ok:
            side = np.array([float(r["side_mm"]) for r in ok])
            gates.append(gate("vision vs FK at the jaw, median", round(float(np.median(side)), 2), LIMITS["side_median_mm"],
                              float(np.median(side)) <= LIMITS["side_median_mm"], "mm", "where the camera sees the jaw vs where the joints say it is"))
            gates.append(gate("vision vs FK at the jaw, worst", round(float(side.max()), 2), LIMITS["side_worst_mm"],
                              float(side.max()) <= LIMITS["side_worst_mm"], "mm"))
            bad = [f"{r['square']}@{r.get('hover_mm', 0):.0f}: {r.get('why', '')}" for r in rows if not r.get("ok")]
            if bad:
                gates[0]["note"] += "; missed: " + "; ".join(bad)[:400]
        reg = d.get("board_from_looks")
        if reg:
            gates.append(dict(name="registration: board vs model (centre shift, yaw)", status="INFO",
                              value=f"{reg.get('shift_mm')} mm, {reg.get('yaw_deg')} deg", limit="-", unit="",
                              note=f"from {reg.get('of_looks')} looks, {reg.get('corners_total')} corners; corners {reg.get('corners_mm')}"))
    st_p = s / "status.json"
    st = json.loads(st_p.read_text()) if st_p.exists() else {"session": str(s), "gates": {}}
    st.setdefault("gates", {})["loopcheck"] = gates
    fail = any(g["status"] == "FAIL" for g in gates)
    st["loopcheck"] = "FAIL" if fail else "PASS"
    st["updated"] = time.strftime("%H:%M:%S")
    tmp = st_p.with_suffix(".tmp")
    tmp.write_text(json.dumps(st, indent=1) + "\n")
    tmp.replace(st_p)
    with (s / "events.jsonl").open("a") as f:
        for g in gates:
            f.write(json.dumps({"t": round(time.time(), 3), "time": time.strftime("%H:%M:%S"), "kind": "gate", "stage": "loopcheck",
                                "msg": g["name"], "gate": g}) + "\n")
    lines = ["", "## loopcheck (the game loop's own looks)", "", "| | check | value | limit | note |", "|---|---|---|---|---|"]
    for g in gates:
        print(f"  [{g['status']:4s}] {g['name']}: {g['value']} {g['unit']} (limit {g['limit']}){'  - ' + g['note'] if g['note'] else ''}")
        lines.append(f"| {g['status']} | {g['name']} | {g['value']} {g['unit']} | {g['limit']} | {g['note']} |")
    with (s / "report.md").open("a") as f:
        f.write("\n".join(lines) + "\n")
    print(f"STAGE loopcheck: {'FAIL' if fail else 'PASS'}")
    return 1 if fail else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
