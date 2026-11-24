"""B-wood numbers (docs/SIMUL_RAIL.md section 3f; issue #202): the user's wooden table (2x4 frame, plywood top), two rows of 4 boards facing, rail on the centre line, base turned along the rail.
Pure arithmetic (no MuJoCo). All inputs marked ASSUMED are assumptions.
  python bwood_calc.py -> prints and writes docs/simul_rail/bwood.json"""
import json
from pathlib import Path

import numpy as np

G = 9.81
OUT = Path(__file__).resolve().parents[2] / "docs" / "simul_rail" / "bwood.json"
MM_IN = 25.4


def table_width(s_mm=60.0, border=25.0, pan_to_playing=75.0, margin=30.0):
    """Minimum table width (mm): two rows, centre line = pan axis, board with border outwards from pan_to_playing - border, plus an outer margin."""
    B = 8 * s_mm + 2 * border
    half = (pan_to_playing - border) + B + margin
    return 2 * half


def row_length(widths, gap):
    return sum(widths) + gap * (len(widths) - 1)


def roll_deflection(k_n_per_um, lever_m, n_wheels=4, M=15.0, reach=0.5):
    K = n_wheels * k_n_per_um * 1e6 * lever_m ** 2                    # N.m/rad
    return K, M / K * reach * 1000                                    # TCP shift in mm for the moment M at the given reach


def main():
    out = {}
    out["table_width_mm"] = {f"{s} mm squares, border {b}, pan-to-playing {g} mm": round(table_width(s, b, g)) for s, b, g in ((60, 25, 75), (60, 25, 100), (60, 30, 100), (57, 25, 100), (55, 25, 100), (50, 25, 100))}
    out["table_width_in"] = {k: round(v / MM_IN, 1) for k, v in out["table_width_mm"].items()}
    out["sheet_48in_mm"] = 1219.2
    out["two_480mm_boards_only_in"] = round(2 * 480 / MM_IN, 1)
    # mixed boards (square mm, border mm) per row; rows must fit the 8 ft table length with clock gaps
    row1 = [(60, 25), (55, 25), (50, 30), (45, 20)]
    row2 = [(57, 25), (53, 25), (48, 25), (40, 20)]
    for name, row in (("row1", row1), ("row2", row2)):
        w = [8 * s + 2 * b for s, b in row]
        out[name] = dict(boards=row, widths_mm=w, length_with_130_gaps_mm=row_length(w, 130), table_length_mm=2438.4)
    # wheels vs rails: roll stiffness
    rows = []
    for k in (0.03, 0.1, 0.2, 1.0, 5.0, 30.0):            # N/um contact stiffness per wheel / per block (ASSUMED range: V-wheels 0.03-1; MGN blocks 5-100)
        for lever, tag in ((0.055, "V-wheels on two beams, lever 55 mm"), (0.02, "V-wheels in the two top grooves of one 4080, lever 20 mm")):
            K, tip = roll_deflection(k, lever)
            rows.append(dict(k_N_per_um=k, case=tag, K_Nm_per_rad=round(K), tip_shift_mm_at_15Nm=round(tip, 2), tip_shift_mm_at_29Nm=round(tip * 29 / 15, 2)))
    K, tip = roll_deflection(30.0, 0.020, n_wheels=4)
    rows.append(dict(k_N_per_um=30.0, case="MGN15H twin rails S=40 mm (blocks)", K_Nm_per_rad=round(K), tip_shift_mm_at_15Nm=round(tip, 3), tip_shift_mm_at_29Nm=round(tip * 29 / 15, 3)))
    out["roll_rows"] = rows
    carriage_w = (3.0 + 0.8) * G                                         # carriage + arm weight, N
    out["uplift_wheels_only"] = dict(carriage_plus_arm_weight_N=round(carriage_w, 1), lever_m=0.055 * 2, lifts_off_above_Nm=round(carriage_w * 0.055, 2),
                                     note="a V-wheel carriage that sits on table-mounted beams has no hold-down: it rocks (one side unloads) above this roll moment; swings give 15 N.m, stalls 29 N.m")
    # tipping of the wooden table
    for kg in (45, 57, 73):
        for W in (1.219, 1.32):
            out.setdefault("tip", []).append(dict(table_kg=kg, width_m=W, tip_SF_fault_37_4Nm=round(kg * G * W / 2 / 37.4, 1), tip_SF_working_15_7Nm=round(kg * G * W / 2 / 15.7, 1), slide_SF_mu0_3_vs_50N=round(0.3 * kg * G / 50.0, 1)))
    # beam screws
    out["beam_screws"] = dict(couple_N_per_side=round(37.4 / 0.13), note="roll couple of the fault envelope over a 130 mm screw stance (80 mm beam + 25 mm brackets); shared by at least 3 brackets (6 wood screws): about 50 N each against a #8 x 1-1/4 in wood screw pull-out of the order of 300 N in 3/4 in plywood (ASSUMED, not tested)")
    # pan: abeam stops
    out["pan"] = dict(delta_deg=2.5, row_up_deg=92.5, row_down_deg=-87.5, limits_deg=[-114.9, 119.9], margin_deg=round(119.9 - 92.5, 1), margin_after_planner_2p5=round(119.9 - 92.5 - 2.5, 1),
                      note="with the stop at the square (carriage follows the target, #220) the pan is exactly +-(90 +- 2.5): margin 27.4 degrees on both rows; no turntable needed")
    OUT.write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1)[:4000])


if __name__ == "__main__":
    main()
