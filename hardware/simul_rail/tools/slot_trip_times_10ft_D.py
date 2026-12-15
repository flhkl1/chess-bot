"""Seconds per captured piece for the captured-slot layout of layout_10ft_D.json: every capture is a carriage round trip board station -> slot station -> board station.
Carriage model (docs/SIMUL_RAIL_OPTION_D.md, src/robot/carriage_driver.py): STS3215 at 12 V, 45 rpm no load (0.222 s per 60 deg datasheet) on the 60T GT2 pulley (120 mm per turn)
= 90 mm/s no load; loaded 70 mm/s (D's 60 to 70); acceleration 400 mm/s2 (driver); settle 2 s after each move for the mast (C: 37 Hz, about 2 s) is reported separately.
Trapezoid profile: t = d / v + v / a for d >= v^2 / a, else 2 sqrt(d / a). Usage: python3 slot_trip_times_10ft_D.py [layout.json]
"""
import json
import sys
from pathlib import Path


def move_s(d, v=70.0, a=400.0):
    d = abs(d)
    if d < 1e-9:
        return 0.0
    return d / v + v / a if d >= v * v / a else 2 * (d / a) ** 0.5


def main(path=None, v=70.0, a=400.0, settle=2.0):
    L = json.loads(Path(path or Path(__file__).resolve().parents[1] / "layout_10ft_D.json").read_text())
    st = {b["id"]: b["station_pan_x"] for b in L["boards"]}
    per = {}
    for s in L["captured_slots"]["slots"]:
        if s["board"] not in st:
            continue                                   # the row's shared spare-queen pool (R{row}POOL): promotions, not captures
        per.setdefault(s["board"], []).append(2 * move_s(s["station_pan_x"] - st[s["board"]], v, a))
    out = {"rev": L["rev"], "v_mm_s": v, "a_mm_s2": a, "boards": {}}
    for b, ts in sorted(per.items()):
        out["boards"][b] = {"captures": len(ts), "mean_s": round(sum(ts) / len(ts), 1), "max_s": round(max(ts), 1), "total_15_s": round(sum(ts), 1),
                            "mean_with_2x_settle_s": round(sum(ts) / len(ts) + 2 * settle, 1)}
    allts = [t for ts in per.values() for t in ts]
    out["all_captures"] = {"n": len(allts), "mean_s": round(sum(allts) / len(allts), 1), "total_min": round(sum(allts) / 60, 1)}
    return out


if __name__ == "__main__":
    print(json.dumps(main(sys.argv[1] if len(sys.argv) > 1 else None), indent=1))
