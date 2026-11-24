"""BOM totals for the three simul-rail variants (docs/SIMUL_RAIL.md Start here and section 12). ALL UNIT PRICES ARE GUESSES except where marked; Amazon blocks price reads here.
R   recommended: one row of 8 on two folding tables, strut cross-bars (10), rails directly on the 4080 beam, twin MGN15 rails, 20 clamps
B   budget: two rows of 4 facing on the two tables side by side (about 2 m of rail), 5 strut cross-bars 1.52 m long, USB 2.0 repeater instead of the optical cable (ASSUMES the wrist camera is USB 2.0), plywood carriage plate
B-  budget-lite: B plus ONE MGN15 rail line (two blocks) and one C-clamp per cross-bar
    python simul_rail_cost.py   -> prints the table and JSON"""
import json

# name: (unit USD guess, qty R, qty B, qty B-, note)
ITEMS = {
    "MGN15 1500 mm rail + block kit": (70, 6, 4, 2, "R: 2 lines x 3 pieces; B: 2 lines x 2 pieces (stroke 1.6 m + blocks); B-: one line"),
    "4080 T-slot 1500 mm": (35, 4, 2, 2, "R: 4800 mm beam; B: 2.1 m"),
    "Superstrut ZA12HS10EG 10 ft strut (VERIFIED $35.57 Home Depot snapshot)": (35.57, 3, 3, 3, "R: 10 bars x 762 mm (4 per stick = 3 sticks); B: 5 bars x 1.52 m (2 per stick = 3 sticks)"),
    "T-nut / bolt kits (M8 and M3)": (30, 1, 1, 1, ""),
    "M8 levelling feet, 8 pack": (10, 3, 2, 2, ""),
    "4 in C-clamp 2-pack (the user owns 2 clamps)": (18, 9, 4, 2, "R 20 clamps, B 10, B- 5"),
    "6061 plate 12 x 12 in (carriage plate)": (30, 1, 0, 0, ""),
    "18 mm plywood carriage plate": (10, 0, 1, 1, "plate loads are small (section 6)"),
    "NEMA17 motor": (25, 1, 1, 1, ""),
    "SKR Mini E3 V3": (35, 1, 1, 1, ""),
    "GT2 pulley pack": (10, 1, 1, 1, ""),
    "GT2 idler pack": (10, 1, 1, 1, ""),
    "GT2 belt 5 m kit": (15, 2, 1, 1, ""),
    "KW12-3 switches": (8, 1, 1, 1, ""),
    "drag chain 15x30 1 m": (12, 3, 2, 2, ""),
    "24 V 10 A supply": (25, 1, 1, 1, ""),
    "USB 3.0 optical extension 10 m": (55, 1, 0, 0, "needs a drag-chain bend-radius test"),
    "USB 2.0 active repeater cable 10 m": (15, 0, 1, 1, "only if the wrist camera is USB 2.0 (unverified)"),
    "25 lb sandbag + sand": (20, 2, 0, 0, "two-row on side-by-side tables: 36 kg across 1.4 m leg span, tip SF about 6 without ballast"),
    "hardware store misc (pads, angle shelf, screws, fuses)": (1, 115, 70, 50, "quantity = USD"),
    "printed PLA parts": (1, 3, 3, 3, "quantity = USD"),
    "chess clocks": (0, 8, 8, 8, "NOT COUNTED: the user owns clocks"),
}
# B-wood (the user's own wooden table, beam screwed into it, no struts/clamps/feet/sandbags): quantities per item (items not listed: 0)
BW_QTY = {"MGN15 1500 mm rail + block kit": 4, "4080 T-slot 1500 mm": 2, "T-nut / bolt kits (M8 and M3)": 1, "18 mm plywood carriage plate": 1, "NEMA17 motor": 1, "SKR Mini E3 V3": 1, "GT2 pulley pack": 1, "GT2 idler pack": 1,
          "GT2 belt 5 m kit": 1, "KW12-3 switches": 1, "drag chain 15x30 1 m": 2, "24 V 10 A supply": 1, "USB 2.0 active repeater cable 10 m": 1, "hardware store misc (pads, angle shelf, screws, fuses)": 40, "printed PLA parts": 3,
          "wooden table: 15/32 plywood ($29.6 HD snapshot) + 12 x 2x4x8 ($3.72) + hardware": 1}
WOOD_TABLE = 99
TABLES = {"two new Lifetime 8 ft": 300, "two Craigslist 8 ft": 90}


# B-wood LEAN (V-wheels on V-slot beams, the arm's own servo bus drives the carriage, loose cable loop): (item, USD, qty). All prices GUESSES except the table sheet/studs and the servo ($24.78 Amazon listing, single servo + driver board)
LEAN = [("table, option C: 15/32 plywood $29.6 + 12 x 2x4 $44.6 + hardware $25", 99, 1), ("V-slot beams, 2 x 2.4 m (6 x 1 m pieces, 2040)", 70, 1), ("12 V-wheels (8 top + 4 hold-down) with eccentric spacers", 55, 1), ("carriage plate (plywood scrap)", 10, 1),
        ("STS3215 12 V servo (drive), $24.78 listing", 25, 1), ("GT2 60T pulley, 2 idlers, 5 m belt, printed hub", 33, 1), ("two 3 m USB 2.0 cables (instead of a repeater), contingency", 16, 1), ("T-nuts and bolts for the beams", 20, 1),
        ("hardware store misc", 25, 1), ("printed PLA parts", 3, 1)]


def totals_lean():
    return round(sum(p * q for _, p, q in LEAN))


def totals_bwood():
    tot = 0.0
    for k, q in BW_QTY.items():
        p = ITEMS[k][0] if k in ITEMS else WOOD_TABLE
        tot += p * q
    return round(tot), round(tot - WOOD_TABLE)


def totals():
    out = {}
    for vi, v in enumerate(("R", "B", "B-")):
        s = sum(p * q[vi] for p, *q, _ in ITEMS.values())
        out[v] = dict(without_tables=round(s), with_new_tables=round(s + TABLES["two new Lifetime 8 ft"]), with_craigslist_tables=round(s + TABLES["two Craigslist 8 ft"]))
    return out




CHANGES = {   # change -> {item: new qty for R}  (each applied alone to R, to show its own saving)
    "two rows of 4 (2 m rail): rails 6->4, beam 4->2, belt 2->1, chain 3->2, clamps 20->10, feet 24->16, no sandbags": {"MGN15 1500 mm rail + block kit": 4, "4080 T-slot 1500 mm": 2, "GT2 belt 5 m kit": 1, "drag chain 15x30 1 m": 2, "4 in C-clamp 2-pack (the user owns 2 clamps)": 4, "M8 levelling feet, 8 pack": 2, "25 lb sandbag + sand": 0},
    "Craigslist tables (two used 8 ft)": {},
    "6 cross-bars instead of 10 (spans 1.1-1.2 m): strut 3->2 sticks, clamps 20->12, feet 24->16": {"Superstrut ZA12HS10EG 10 ft strut (VERIFIED $35.57 Home Depot snapshot)": 2, "4 in C-clamp 2-pack (the user owns 2 clamps)": 5, "M8 levelling feet, 8 pack": 2},
    "one clamp per cross-bar (near edge only): clamps 20->10": {"4 in C-clamp 2-pack (the user owns 2 clamps)": 4},
    "one MGN15 rail line instead of two: kits 6->3": {"MGN15 1500 mm rail + block kit": 3},
    "USB 2.0 repeater instead of optical USB 3": {"USB 3.0 optical extension 10 m": 0, "USB 2.0 active repeater cable 10 m": 1},
    "18 mm plywood carriage plate instead of 6 mm aluminium": {"6061 plate 12 x 12 in (carriage plate)": 0, "18 mm plywood carriage plate": 1},
    "less hardware-store misc (plywood chain shelf, fewer screws)": {"hardware store misc (pads, angle shelf, screws, fuses)": 65},
}


def savings():
    base = sum(p * q[0] for p, *q, _ in ITEMS.values())
    out = {}
    for name, ch in CHANGES.items():
        s = 0.0
        for k, (p, *q, _) in ITEMS.items():
            s += p * ch.get(k, q[0])
        out[name] = round(base - s + (210 if name.startswith("Craigslist") else 0))
    return out


if __name__ == "__main__":
    print(json.dumps(totals(), indent=1))
    print("B-wood LEAN total (with the table):", totals_lean())
    print("B-wood total, without the table:", totals_bwood()[1], "with the table:", totals_bwood()[0])
    print(json.dumps(savings(), indent=1))
