"""Power sheet arithmetic for the 10 ft simul table (guide section 6.5, carriage rev 5b).  stdlib only: python3 power_check.py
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
print("5 V path: Pi worst %.1f W -> %.2f A at 12 V (buck 90 percent); hub + 4 cameras worst %.1f W (%.1f A at 5 V) -> %.2f A at 12 V; total %.2f A" % (PI_W, I_12_PI, HUB_W, HUB_W / 5, I_12_HUB, I_12_PI + I_12_HUB))
print("  Pi buck (5 A part): 3.0 A = 60 percent; hub buck (5 A part): %.1f A = %.0f percent.  One 5.5 A part for both would be %.1f A = %.0f percent." % (HUB_W / 5, 100 * HUB_W / 5 / 5, 3.0 + HUB_W / 5, 100 * (3.0 + HUB_W / 5) / 5.5))
print()
print("Branch table (rating source in the guide, section 6 item 5):")
for r in (("trunk", "14 AWG pair 4.57 m + 2 x XT60 (30 A cont.)", "F1 20 A at the supply end", "hard short in the trunk only; it cannot trip on the %.0f A stall" % full),
          ("arm", "16 AWG lead 0.3 m -> bus board SCREW terminal (rating CHECK; the barrel jack is not used)", "F2 7.5 A", "a full stall (16.2 A, 216 percent) opens it in seconds; a 2 to 3 servo stall (5.4 to 8.1 A) does not"),
          ("servo 7", "18 AWG lead -> its own board -> 3-pin cable (contact rating CHECK, about 2 to 3 A)", "F3 5 A", "clears a short; the servo's Torque_Limit 600 and overload latch keep it at 1.7 A"),
          ("Pi + hub", "18 AWG lead -> 2 bucks; 12 V side worst %.1f A" % (I_12_PI + I_12_HUB), "F4 5 A", "short in the bucks or leads")):
    print("  %-9s %-95s %-26s %s" % r)
