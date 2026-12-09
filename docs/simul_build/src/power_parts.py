"""ONE source for the power system's priced parts (guide section 6 item 5, order table, whole-build total).  stdlib only.
power_check.py (hardware/simul_rail/tools) and table_layout.whole_build() import this; the guide's numbers are checked against it by table_layout.guide_matches().
Prices are from listings READ 2026-12-08 (see the guide's order table); shipping and tax are NOT included.  Carriage rev 5d (2026-12-08): DDR-60G-5 converter (main's decision)."""
SUPPLY = ("12 V 29 A supply Mean Well LRS-350-12", 32.00)                  # stock unconfirmed
WIRE = ("14 AWG silicone pair, 15 ft", 33.75)                              # 15 ft x 2.25
XT60 = ("XT60 pairs x3", 8.85)                                              # 3 x 2.95 (the 5-for-$2.77 price gives 8.31; the guide's low case 7.50)
XT60_LOW = 7.50
CONVERTER = ("5 V converter Mean Well DDR-60G-5 (Bravo Electro)", 34.20)   # fallback SD-50A-5 32.70; two Pololu D24V50F5 65.90
FUSE_HOLDERS = [("F1 #78327 14 AWG 25 A", 1.73), ("F2 #78326 16 AWG 20 A", 1.66), ("F3 #78325 18 AWG 10 A", 1.29), ("F4 #78326 16 AWG 20 A", 1.66)]   # Del City
FUSE_PACKS = [("20 A #78205 x10", 2.65), ("7.5 A #78075 x10", 2.92), ("5 A #78055 x10", 2.65)]                                                                 # Del City, per pack of 10
POWER = [SUPPLY, WIRE, XT60, CONVERTER, ("4 fuse holders", round(sum(p for _, p in FUSE_HOLDERS), 2)), ("3 fuse packs", round(sum(p for _, p in FUSE_PACKS), 2))]
def total(low=False):
    """sum of every power line; low=True uses the cheaper XT60 estimate"""
    return round(sum(p for n, p in POWER) - ((XT60[1] - XT60_LOW) if low else 0.0), 2)
def without_fuses(low=False):
    return round(total(low) - sum(p for n, p in POWER if n.startswith(("4 fuse", "3 fuse"))), 2)
PI5_CONVERTER = ("5 V converter Mean Well RSD-60G-5 (Pi 5 variant)", 43.70)      # Bravo Electro, read 12-08; replaces CONVERTER if the Pi is a Pi 5
PI5_DELTA = round(PI5_CONVERTER[1] - CONVERTER[1], 2)                              # +9.50
def total_pi5(low=False):
    return round(total(low) + PI5_DELTA, 2)
FALLBACKS = {"SD-50A-5": 32.70, "two Pololu D24V50F5": 65.90}
if __name__ == "__main__":
    for n, p in POWER: print("%-52s %7.2f" % (n, p))
    print("total %.2f (low %.2f); without fuses %.2f (low %.2f)" % (total(), total(True), without_fuses(), without_fuses(True)))
    print("Pi 5 variant (RSD-60G-5): delta +%.2f, total %.2f" % (PI5_DELTA, total_pi5()))
