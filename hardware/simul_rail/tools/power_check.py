"""Power sheet arithmetic for the 10 ft simul table (guide section 6.5, carriage rev 5d, geometry rev 7).  stdlib only: python3 power_check.py
Prints: wire drop per load, the stall case against the supply's overload point, and a per-branch table (conductor, connector, fuse, what the fuse does and does not protect).
Every input is an estimate unless the comment names a source.  DRAFT."""
AWG14_MOHM_M = 8.29          # 14 AWG, 2.08 mm2, copper, 20 C (standard wire table; the ProtoSupplies listing gives no area or ampacity)
RUN_M = 4.57                 # 15 ft pair as bought: 4.57 m each way, so 9.14 m of conductor in the loop
V_SUPPLY = 12.0              # LRS-350-12 adjustable 10.2..13.8 V (Mean Well spec), set to 12.0
CONN_V = 0.05                # allowance: 2 XT60 pairs + fuse holder at about 1 mOhm per contact pair (estimate)
HOT = 1.12                   # copper at about 50 C
R_LOOP = 2 * RUN_M * AWG14_MOHM_M / 1000          # ohm, both conductors
STALL, NOLOAD = 2.7, 0.2     # STS3215 at 12 V (Waveshare ST3215 wiki)
S7_LIMIT = 600 / 1000        # servo 7 Torque_Limit 600/1000 -> about 0.2 + 2.5 * 0.6 A
I_S7 = NOLOAD + (STALL - NOLOAD) * S7_LIMIT      # 1.7 A
I_5V = 1.1                   # Pi, hub, cameras typical, at 12 V (13.2 W)
PI_W, HUB_W = 3.0 * 5.1, (4 * 0.5 + 0.1) * 5.0   # worst: Pi 4 at its 3 A rating, hub with 4 cameras at the USB 2.0 limit
I_12_PI, I_12_HUB = PI_W / (0.90 * 12), HUB_W / (0.90 * 12)
cases = [("typical", 4.7), ("worst, 2 arm servos stalled + servo 7 at limit + 5 V", 2 * STALL + I_S7 + I_5V),
         ("3 arm servos stalled", 3 * STALL + I_S7 + I_5V), ("full stall: 6 arm servos + servo 7 at limit + 5 V", 6 * STALL + I_S7 + I_5V),
         ("full stall, servo 7 also at 100 percent", 7 * STALL + I_5V)]
print("loop resistance %.1f mOhm (cold), %.1f mOhm (50 C)" % (R_LOOP * 1e3, R_LOOP * HOT * 1e3))
print("%-58s %6s %7s %8s %9s" % ("case", "A", "drop V", "hot V", "V at box"))
for n, i in cases:
    d = i * R_LOOP + CONN_V; dh = i * R_LOOP * HOT + CONN_V
    print("%-58s %6.1f %7.2f %8.2f %9.2f" % (n, i, d, dh, V_SUPPLY - dh))
print()
for name, rated, lo, hi in (("LRS-150-12", 12.5, 1.10, 1.40), ("LRS-350-12", 29.0, 1.10, 1.40)):
    print("%s: %.1f A rated, hiccup overload at %.1f to %.1f A (datasheet: 110 to 140 percent of rated power)" % (name, rated, rated * lo, rated * hi))
full = cases[3][1]
print("full stall %.1f A: LRS-150-12 %s; LRS-350-12 %s (%.0f percent of rated)" % (full, "HICCUPS (rail collapses, Pi resets)" if full > 12.5 * 1.10 else "holds", "holds" if full < 29 * 1.10 else "HICCUPS", 100 * full / 29))
print()
# 5 V path, rev 5d: ONE Mean Well DDR-60G-5 (main's decision, 12-08).  Datasheet DDR-60 (read 12-08, page 1 and 3 and the unit's own label "5V 8.1A (9-18Vin), 5V 10.8A (18-36Vin)"):
# input 9-36 V, output adjustable 4.5-5.5 V, efficiency 87.5 percent typ., 216 g; with an input of 18 V or less the load is derated to 75 percent (8.1 A) up to 50 C ambient (curve read), so at 12 V and 40 C it gives 8.1 A, NOT 10.8 A.
# Fallback: SD-50A-5 (10 A, 70 percent, 100 percent load up to 40 C, 430 g).  Two Pololu D24V50F5 are the Pi 4 only fallback.
# RSD-60G-5 (datasheet RSD-60, read 12-08): 12 A, 9-36 V, 88 percent, 290 g, 128 x 60 x 25 screw mount, 100 percent to 55 C; its input derating (right-hand curve) runs from 80 percent at 9 V to 100 percent at 18 V: 86.7 percent = 10.4 A at 12 V, 82.9 percent = 9.95 A at 10.3 V.
CONV = {"DDR-60G-5": dict(amps=10.8 * 0.75, eff=0.875, kg=0.216, vmin=9.0), "RSD-60G-5": dict(amps=12.0 * (0.80 + 0.20 * (12 - 9) / 9), eff=0.88, kg=0.29, vmin=9.0), "SD-50A-5": dict(amps=10.0, eff=0.70, kg=0.43, vmin=9.2)}
V_OUT = 5.2
PI5_W = 5.0 * 5.1                  # Pi 5 at its 5 A supply rating
HUB_A = HUB_W / 5.0
R_PIG = 1.2 * 13.2e-3              # 1.2 m round trip of 16 AWG (13.2 mOhm per m)
v_box_hot = V_SUPPLY - cases[3][1] * R_LOOP * HOT - CONN_V
for cname, cv in CONV.items():
    print("5 V path, ONE %s (usable %.1f A at 12 V in and 40 C, %.1f percent, %.0f g, min input %.1f V), set to %.1f V; box at %.1f V in the hot full stall (margin %.1f V)" % (cname, cv["amps"], 100 * cv["eff"], 1000 * cv["kg"], cv["vmin"], V_OUT, v_box_hot, v_box_hot - cv["vmin"]))
    print("  %-6s %7s %8s %10s %10s %10s %8s %10s %s" % ("Pi", "load A", "of usable", "rating/ld", "12 V in A", "at 10.3 V", "heat W", "Pi sees V", "margin rule (rating >= 1.3 x load)"))
    for name, pw in (("Pi 4", PI_W), ("Pi 5", PI5_W)):
        p_out = pw + HUB_W; a5 = p_out / 5.1; p_in = p_out / cv["eff"]; drop = (pw / 5.1) * R_PIG
        print("  %-6s %7.1f %7.0f%% %10.2f %10.1f %10.1f %8.1f %10.2f %s" % (name, a5, 100 * a5 / cv["amps"], cv["amps"] / a5, p_in / 12, p_in / 10.3, p_in - p_out, V_OUT - drop, "PASS" if cv["amps"] >= 1.3 * a5 else "FAIL (needs %.1f A)" % (1.3 * a5)))
print("  (Pi 4 worst: Pi 15.3 W + hub 10.5 W = 5.1 A at 5.1 V; Pi 5 worst: Pi 25.5 W + hub 10.5 W = 7.1 A: both are the supply RATINGS, a real Pi 5 with a hub of 4 cameras is lower.)")
print("  Fallback, two Pololu D24V50F5 (5 A each): Pi 4 case Pi 3.0 A = 60 percent, hub %.1f A = %.0f percent; a Pi 5 alone is 5.0 A = 100 percent of one part (does NOT work)." % (HUB_A, 100 * HUB_A / 5))
# mast with the converter assembly (guide section 6 item 4): first mode of a cantilever, a point mass m at height a above the foot counts as m * (1.5 (a/L)^2 - 0.5 (a/L)^3)^2 at the tip
import math
L_M = 0.635
E_, I_ = 200e9, (25.4 ** 4 - (25.4 - 2 * 1.214) ** 4) / 12 * 1e-12
c_beam = L_M ** 3 / (3 * E_ * I_); c_foot = L_M ** 2 / min(2 * 0.6e6 * (0.082 / 2) ** 2 * 2, 4 * 0.6e6 * 0.045 ** 2)
m_eff0 = 0.40 + 0.25 + 0.236 * 0.77
f0 = math.sqrt(1 / ((c_beam + c_foot) * m_eff0)) / (2 * math.pi)
# assemblies: unit + printed plate (and rail) + ties, screws, leads; a point mass at height a above the foot counts as m * (1.5 (a/L)^2 - 0.5 (a/L)^3)^2 at the tip
for nm, z_c, m_conv in (("DDR-60G-5 + dc_plate + dc_rail", 240, 0.216 + 0.045 + 0.025), ("RSD-60G-5 + dc_plate_rsd", 250, 0.290 + 0.070 + 0.025)):
    a_conv = (z_c - 62) / 1000.0; tipfac = (1.5 * (a_conv / L_M) ** 2 - 0.5 * (a_conv / L_M) ** 3) ** 2
    f1 = math.sqrt(1 / ((c_beam + c_foot) * (m_eff0 + m_conv * tipfac))) / (2 * math.pi)
    print("mast first mode with %s (%.0f g at z %d, tip-equivalent %.4f kg): %.2f Hz without, %.2f Hz with (pass 10 Hz; estimate, foot compliance assumed)" % (nm, 1000 * m_conv, z_c, m_conv * tipfac, f0, f1))
print("roll: either assembly sits at platform y = 0, so it adds no roll moment about the rail line; it adds 0.29 kg (DDR) or 0.39 kg (RSD) of dead load on the trucks")
import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3] / "docs" / "simul_build" / "src"))
import power_parts as PP
print("power parts (ONE source, docs/simul_build/src/power_parts.py): total $%.2f ($%.2f with the cheaper XT60 estimate); without fuses $%.2f; Pi 5 variant (RSD-60G-5) +$%.2f = $%.2f" % (PP.total(), PP.total(True), PP.without_fuses(), PP.PI5_DELTA, PP.total_pi5()))
print()
print("Branch table (rating source in the guide, section 6 item 5):")
for r in (("trunk", "14 AWG pair 4.57 m + 2 x XT60 (30 A cont.)", "F1 20 A at the supply end", "hard short in the trunk only; it cannot trip on the %.0f A stall" % full),
          ("arm", "16 AWG lead 0.3 m -> bus board SCREW terminal (rating CHECK; the barrel jack is not used)", "F2 7.5 A", "a full stall (16.2 A, 216 percent) opens it in seconds; a 2 to 3 servo stall (5.4 to 8.1 A) does not"),
          ("servo 7", "18 AWG lead -> its own board -> 3-pin cable (contact rating CHECK, about 2 to 3 A)", "F3 5 A", "clears a short; the servo's Torque_Limit 600 and overload latch keep it at 1.7 A"),
          ("Pi + hub", "16 AWG lead -> DDR-60G-5 (about 4 A in at its 8.1 A usable output and 10.3 V in)", "F4 7.5 A", "short in the converter or leads; 53 percent of F4 at the Pi 5 worst case")):
    print("  %-9s %-95s %-26s %s" % r)
