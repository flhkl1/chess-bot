"""One command per measurement from the in-person session (#400): turn the number into the model input and print what to re-run. No data is committed by this tool;
--apply edits the working-tree file and says which. `--root DIR` points at another checkout or a test copy (default: this repo). Dry run by default.

  python after_session.py pin --slack-mm 63.0 [--slack-lift-deg -33] [--apply]           # the slack point (pin distance where the spring just goes taut) = Lp -> spring_measured.json; alt: --hook-offset H (mm per hook)
  python after_session.py camera --grams 41 [--apply]                                      # wrist camera + mount grams -> masses_pla.json wrist_camera.measured_g
  python after_session.py clamp --kgf 70 [--share 0.6]                                     # measured clamp force (kgf per clamp) and shoe ear share -> anti-tip SF and the T11 verdict, from the stored results
  python after_session.py joint --joint elbow_flex --play-mm 4 --radius-mm 500 [--slip-deg 0] # backlash / spline slip -> a ready comment for #71 (add --post to post it)
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
SIM_PIN_MM = {"upright (lift 0)": 86.88, "rest (lift -52)": 54.47}     # pin-centre distances of the sim (results/structural/spring_measured_loads.json)
RISERS = (0, 40, 60)
T11 = ((86.0, "PASS"), (34.0, "LIMITED"), (0.0, "FAIL"))                # kgf per clamp, README / USER_CHECKLIST T11 bands (no riser: 86; 40 mm: 91; 60 mm: 93)
BAND_KGF = {0: 86.0, 40: 91.0, 60: 93.0}


def _load(p):
    return json.loads(Path(p).read_text())


def _sim_len_mm(lift_deg):
    """Pin-centre distance of the sim at a shoulder_lift angle: base pin (-110, +40) mm from the lift axis (x forward, z up), arm pin 58 mm along the upper arm and 25 mm behind its centreline
    (scene._add_spring); reproduces 86.88 mm at lift 0 and 54.47 mm at -52 deg."""
    t = math.radians(lift_deg)
    x = -25.0 * math.cos(t) + 58.0 * math.sin(t)
    z = 58.0 * math.cos(t) + 25.0 * math.sin(t)
    return math.hypot(x + 110.0, z - 40.0)


def pin(a):
    p = Path(a.root) / "src/robot/arms/spring_measured.json"
    S = _load(p)
    k, IT, wire, empty = S["rate_N_per_mm"], S["initial_tension_N"], S["wire_mm"], S["empty_length_mm"]
    if a.slack_mm is not None:
        Lp, src = a.slack_mm, "slack-point measurement"
    else:
        Lp, src = empty - 2 * wire + 2 * a.hook_offset, f"hook-to-pin-centre {a.hook_offset:g} mm per hook"
    H = (Lp - empty + 2 * wire) / 2
    inside = empty - 2 * wire
    out = [f"Lp = {Lp:.2f} mm pin-centre distance ({src}); file has {S['pull_start_pin_centre_mm']}",
           f"candidates: README sign (+2 x 3.1) = {inside + 6.2:.1f} mm; taut-between-pins (inside-hook length {inside:.1f} - 5 mm pin) = {inside - 5.0:.1f} mm; measured is {abs(Lp - (inside + 6.2)):.1f} mm from the first, {abs(Lp - (inside - 5.0)):.1f} mm from the second",
           f"implied hook-to-pin-centre offset H = {H:+.2f} mm per hook (Lp = {empty:g} - 2 x {wire:g} + 2 H)"]
    if a.slack_lift_deg is not None:
        Ls = _sim_len_mm(a.slack_lift_deg)
        out.append(f"cross-check: at shoulder_lift {a.slack_lift_deg:g} deg the sim's pin distance is {Ls:.1f} mm; measured Lp {Lp:.1f} mm ({Lp - Ls:+.1f} mm: "
                   + ("consistent, the angle readout and the anchors agree" if abs(Lp - Ls) <= 2.0 else "NOT consistent: anchors off, or the angle readout is offset/flipped; check before trusting either") + ")")
    out.append("forces with this Lp (0.335 N/mm, 3.1 N)  [stop = the +100 deg hard stop, rating 40 N]: " + ", ".join(
        f"{n} {IT + k * (L - Lp):.1f} N" if L > Lp else f"{n} slack" for n, L in (("lift 0", _sim_len_mm(0)), ("+57", _sim_len_mm(57)), ("+75", _sim_len_mm(75)), ("stop", _sim_len_mm(100)))))
    if IT + k * (_sim_len_mm(100) - Lp) > 40.0:
        out.append("WARNING: the force at the +100 deg stop exceeds the 40 N rating with this Lp: keep the software lift limit and tell structural")
    for name, val in (("upright (lift 0)", a.upright), ("rest (lift -52)", a.rest)):
        if val is not None:
            out.append(f"pin distance {name}: measured {val:.1f} mm, sim {SIM_PIN_MM[name]:.1f} mm, difference {val - SIM_PIN_MM[name]:+.1f} mm"
                       + ("  <- anchors are not where the model has them: stop and tell structural" if abs(val - SIM_PIN_MM[name]) > 2.0 else ""))
    if a.apply:
        S["hook_to_pin_centre_mm"] = round(H, 3)
        S["pull_start_pin_centre_mm"] = round(Lp, 2)
        S["pull_start_source"] = src + " (after_session.py)"
        p.write_text(json.dumps(S, indent=2) + "\n")
        out.append(f"WROTE {p} (do not commit it as data without main's OK)")
        out += ["re-run (dibs): pytest ik_chess/tests/test_spring_law.py ik_chess/tests/test_springviz.py ik_chess/tests/test_rest_pose.py",
                "                 python src/robot/analysis/structural/spring_measured_loads.py   (STRUCT_PLA_MASSES=1; new peak torque, rest load, force at the stops)",
                "                 python hardware/so101_extended_print/tools/spring_pin_check.py   (boss SF; its lengths are fixed, the law follows the JSON)",
                "                 the long-arm scorecard of PR #399 (ik_chess/scripts/scorecard.py --arm long --board b57 --riser-mm 60 --set fide_c02 --game tour_k --seed 1 --max-plies 8)"]
    return out


def camera(a):
    p = Path(a.root) / "hardware/so101_extended_print/masses_pla.json"
    d = _load(p)
    c = d["wrist_camera"]
    old = c["measured_g"] if c.get("measured_g") is not None else c["total_g"]
    out = [f"wrist camera + mount: {a.grams:g} g measured (model used {old:g} g)",
           f"shoulder load changes by about {0.18 * (a.grams - old):+.1f} points of stall and the elbow by about {0.10 * (a.grams - old):+.1f} (traced 2026-12-03: 35 g = 6.4 / 3.5 points)"]
    if a.apply:
        c["measured_g"] = a.grams
        p.write_text(json.dumps(d, indent=1) + "\n")
        out.append(f"WROTE {p}")
        out += ["re-run (dibs): STRUCT_PLA_MASSES=1 python src/robot/analysis/structural/joint_load_margins.py   (shoulder / elbow % of stall, lag at P16)",
                "                 ik_chess/tests/test_distal_mass.py (the sim reads the same number); the IK sims pick it up from masses_pla.json"]
    return out


def clamp(a):
    out = []
    share0 = 0.71
    share = a.share if a.share is not None else share0
    out.append(f"clamp {a.kgf:g} kgf per clamp, ear share {share:g} (model: 80 kgf, {share0}); SF scales with kgf x share, so the stored rows are rescaled (no re-run needed)")
    for r in RISERS:
        f = Path(a.root) / "results/structural" / ("antitip_clamp_margins_spm.json" if r == 0 else f"antitip_clamp_margins_spm_riser{r}.json")
        if not f.exists():
            out.append(f"riser {r}: {f} missing")
            continue
        rows = _load(f)["rows"]
        k = (a.kgf / 80.0) * (share / share0)
        worst = []
        for row in rows:
            sf = row["sf_tip_at_80kgf"] * k
            worst.append((sf / row["target_sf"], sf, row["target_sf"], row["case"]))
        worst.sort()
        wr, wsf, tg, wc = worst[0]
        env = next(row for row in rows if "blocked TCP" in row["case"] and "envelope" in row["case"])
        env_sf = env["sf_tip_at_80kgf"] * k
        verdict = next(v for lim, v in T11 if a.kgf >= lim) if share == share0 else "recompute the band (share changed)"
        out.append(f"riser {r:2d} mm: envelope blocked-TCP SF {env_sf:.2f} (target 1.5, needs {BAND_KGF[r]:.0f} kgf at share {share0}); weakest case vs its target: SF {wsf:.2f} / {tg:g} = {wr:.2f}x '{wc[:60]}'")
    out.append(f"T11 step 1 verdict by force alone: {next(v for lim, v in T11 if a.kgf >= lim)} (86 kgf = PASS, 34-85 LIMITED, under 34 FAIL; the TCP <= 250 mm rule stays the second layer)")
    return out


def joint(a):
    deg = math.degrees(a.play_mm / a.radius_mm)
    body = (f"Measured at the real arm: **{a.joint}** play {a.play_mm:g} mm at {a.radius_mm:g} mm radius = **{deg:.2f} deg**"
            + (f"; spline/horn slip {a.slip_deg:g} deg" if a.slip_deg is not None else "") + ". Procedure: #400 (backlash: push by hand both ways, servo torque on; slip: paint-pen marks, teleop stage 1). "
            "Where it goes: the follower backlash row of this issue, the IK servo model's lash/deadband if it exceeds the placement budget, and the placement error budget (a deg at the wrist is about 9 mm at 500 mm).")
    return [body]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=str(HERE.parents[3]))
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("pin"); g = s.add_mutually_exclusive_group(required=True); g.add_argument("--slack-mm", type=float); g.add_argument("--hook-offset", type=float); s.add_argument("--slack-lift-deg", type=float); s.add_argument("--upright", type=float); s.add_argument("--rest", type=float); s.add_argument("--apply", action="store_true"); s.set_defaults(f=pin)
    s = sub.add_parser("camera"); s.add_argument("--grams", type=float, required=True); s.add_argument("--apply", action="store_true"); s.set_defaults(f=camera)
    s = sub.add_parser("clamp"); s.add_argument("--kgf", type=float, required=True); s.add_argument("--share", type=float); s.set_defaults(f=clamp)
    s = sub.add_parser("joint"); s.add_argument("--joint", required=True); s.add_argument("--play-mm", type=float, required=True); s.add_argument("--radius-mm", type=float, required=True)
    s.add_argument("--slip-deg", type=float); s.add_argument("--post", action="store_true"); s.set_defaults(f=joint)
    a = ap.parse_args(argv)
    lines = a.f(a)
    print("\n".join(lines))
    if a.cmd == "joint" and a.post:
        subprocess.run(["gh", "issue", "comment", "71", "--body", lines[0]], check=True)
    return lines


if __name__ == "__main__":
    main()
