"""Hand-guided touches of the FIXED (bottom) jaw on board points (main 2026-12-05, Andrew). The arm goes limp; for every point type its
name and press Enter: the full joint vector is saved (the fixed jaw's tip is computed from the arm geometry afterwards, not the TCP).
  default: EVERY lattice point (the 9 x 9 square corners), snake order from a1's outer corner: just press Enter at each.
  names: Lf,r = lattice point on file line f and rank line r (0..8; L0,0 = a1's outer corner, L8,8 = h8's), a square (e4 = its centre),
  or e4/f5 (= e5/f4: the corner where those squares meet). 's' skips the suggested point, 'u' undoes the last one, 'q' finishes."""
import sys, time, json
from pathlib import Path
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.driver import LeRobotDriver, Units
from real.twin import Twin
from real.boardlayout import default_board_model
cfg = Config.load("calib/ik_real_long.json")
out = Path(sys.argv[1] if len(sys.argv) > 1 else "calib/main42/touch_pts.jsonl")
SUGGEST = [f"L{f},{r}" for r in range(9) for f in (range(9) if r % 2 == 0 else range(8, -1, -1))]
FILES = "abcdefgh"
def describe(lab):
    if not lab.startswith("L"):
        return lab
    f, r = map(int, lab[1:].split(","))
    sq = [f"{FILES[ff]}{rr + 1}" for ff in (f - 1, f) for rr in (r - 1, r) if 0 <= ff < 8 and 0 <= rr < 8]
    if len(sq) == 1:
        return f"the outer corner of {sq[0]}"
    if len(sq) == 2:
        return f"the edge point between {sq[0]} and {sq[1]}"
    return "where " + ", ".join(sq) + " meet"
print(__doc__)
print(f"{len(SUGGEST)} lattice points, snake order: rank line 0 (the a1-h1 edge) from a to h, then back, ...")
print("The arm goes LIMP now. HOLD IT.")
if input("Type 'FREE DRIVE' to continue: ").strip() != "FREE DRIVE":
    sys.exit("not confirmed")
drv = LeRobotDriver(cfg, Units.from_config(cfg)); drv.connect(); drv.torque_off()
twin = Twin(cfg, default_board_model())
k = 0
try:
    while True:
        sug = SUGGEST[k] if k < len(SUGGEST) else ""
        lab = input(f"\n[{k + 1}/{len(SUGGEST)}] touch the fixed jaw's tip on {sug} ({describe(sug)}) and press Enter  (s = skip, u = undo, q = finish, or type another name): " if sug else "\nAll done: press Enter (or q) to finish, or type a name: ").strip()
        if lab == "q" or (not lab and not sug):
            break
        if lab == "s":
            print("  skipped", sug); k += 1; continue
        if lab == "u":
            lines = out.read_text().splitlines() if out.exists() else []
            if lines:
                out.write_text("\n".join(lines[:-1]) + ("\n" if len(lines) > 1 else "")); print("  removed:", lines[-1][:60]); k = max(0, k - 1)
            continue
        lab = lab or sug
        qs = [list(map(float, drv.read_q())) for _ in range(5) if time.sleep(0.05) is None]
        q = [sum(v) / len(v) for v in zip(*qs)]
        p = (twin.tcp_of(q[:5]) * 1000.0).tolist()
        with open(out, "a") as f:
            f.write(json.dumps({"label": lab, "q": q, "tcp_mm": p, "t": time.strftime("%H:%M:%S")}) + "\n")
        print(f"  saved {lab} ({describe(lab)}): TCP x {p[0]:.1f} y {p[1]:.1f} z {p[2]:.1f} mm (joints saved; the jaw tip is computed later)")
        if lab == sug:
            k += 1
finally:
    drv.close()
    print("\nTorque is still OFF: support the arm. Tell the main agent you're done.")
    input("Press Enter to close this window.")
