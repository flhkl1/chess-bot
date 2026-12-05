"""Single source of text for the OPTION A (V-wheel) build manual: BOM with ESTIMATED prices, tools, inserts, tallies.  Used by wheel_pages.py and md_build_wheel.py.
All prices are estimates from docs/SIMUL_RAIL.md section 3g and typical US prices; nothing is ordered."""
import sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/"tools"))
import wheel_roll_model as M

DRAFT = ("DRAFT: not final, not verified on hardware. Open: wheel bench test (#229), station positions (#345, #315), cable route (mini chain in the gap), arm base hold-down on the carriage (#61), servo mount hole pattern, 12 V supply headroom.")
INSERT_ASSUMPTION = (
    "ASSUMPTION (please confirm): the ATHYUTH 121-piece kit of zinc-plated steel, hex-socket, flanged screw-in threaded inserts for wood "
    "(M4x10 x30, M5x10 x30, M6x10 x20, M6x15 x15, M8x15 x10, M8x20 x10, M10x25 x6). The listing and its drawings were not opened here, "
    "so the pilot-hole sizes below are typical values for this kind of insert in softwood. TEST EVERY SIZE ON A SCRAP OF THE SAME 2x4 FIRST.")
INSERTS = [
    ("M4x10", 30, "7.0", "6.0", "3", "not used (spares)"),
    ("M5x10", 30, "8.0", "7.0", "4", "18 beam brackets (9 per beam, INNER side) + 2 chain end = 20; 10 spare"),
    ("M6x10", 20, "10.0", "8.5", "5", "not used (spares)"),
    ("M6x15", 15, "10.0", "8.5", "5", "not used (spares)"),
    ("M8x15", 10, "12.5", "11.0", "6", "not used (spares)"),
    ("M8x20", 10, "12.5", "11.0", "6", "not used (spares)"),
    ("M10x25", 6, "15.0", "13.5", "8", "not used (spares)"),
]
INSERT_NOTES = [
    "Pilot hole depth = insert length + 2 mm (12 mm for M5x10); tape a flag on the bit as a depth stop. Drill square (guide block or drill stand).",
    "Edge distance in the 38 x 89 mm plank face: keep every insert centre at least 2 x its outer diameter from a plank edge (M5: 16 mm) and at least 40 mm from a plank end. The beam line is the SEAM between planks 6 and 7; the bracket inserts are 42 mm off it (inside the gap, under the bracket feet): 42 mm from the seam edge and 47 mm from the far edge of the plank: OK. The 2 chain-end inserts at y = -25.5 are 25.5 mm from the seam edge: OK.",
    "M5x10 is 10 mm long in a 38 mm plank: 26 mm of wood stays under it. Only the M5 size is used here: nothing structural hangs from the other sizes.",
    "Screw in with the 4 mm hex key until the flange sits flat; stop when it seats (do not crush the flange into the fibre). If it spins without biting (hole too big), glue it with epoxy or move to the next size down.",
    "Pull-out in pine is not published for these inserts. Load per bracket here is small (the beams are not loaded by the arm's roll: the wheels clamp the CARRIAGE between the beams; about 25 N per bracket at the 29 N.m stall). Test one insert by hanging 20 kg from an M5 bolt before relying on them.",
]

# item, qty, spec, note, est. USD
BUY = [
    ("2040 V-slot aluminium, 1000 mm, black or silver, true V-slot (NOT T-slot)", "6", "20 x 40 mm, V-slot grooves on all faces; 2 lines of 2.62 m = 3 pieces each", "SIMUL_RAIL.md 3h (anguadar 6-pack, B0B9WYKGWZ); check V-slot", "70"),
    ("V-wheels, SOLID POLYCARBONATE (not Delrin/POM: creeps less, assumption), 24 mm, 625 bearing, 5 mm bore", "18 (+2 spare)", "two 10-packs; check the groove is a V-slot wheel; PC wheels are less common than POM: availability and price unchecked (POM 10-pack is about $15)", "SIMUL_RAIL.md 3h lists POM (Redrex 10-pack); PC: not sourced", "40"),
    ("Eccentric spacers, 5 mm bore, 6 mm high", "18 (+2 spare)", "one 20-pack: the sideways preload of each wheel", "SIMUL_RAIL.md 3h (B0HJ2J7HKC)", "8"),
    ("M5 x 60 bolts + nylon-lock nuts + washers", "18", "wheel axles; 8.8 steel or better (the axle sets the sideways stiffness)", "hardware store", "10"),
    ("M5 spacers/standoffs 15 mm (plain, 5.5 bore)", "18", "between the eccentric and the wheel (plate underside 56 mm)", "hardware store", "9"),
    ("20 x 20 L-brackets (3 mm steel), 5.5 mm holes, foot cut to 15 mm", "18", "beam to deck, INNER lower slot, foot into the gap; one M5 T-nut + M5x10 bolt each (cut the 20 mm foot to 15 mm and chamfer it)", "hardware or online", "12"),
    ("M5 slot T-nuts for a 6 mm slot + M5x10 bolts", "60 + 60", "brackets (18), joint plates (8), anchor bars (4), stops (8), chain end (2), spares", "any V-slot hardware kit", "18"),
    ("Straight joining plates for 20-series (side face)", "4", "joints of the 3 pieces per beam line: outer upper slot", "NOT sourced", "8"),
    ("6061 aluminium plate 1/4 in (6.35 mm), 12 x 12 in (or 6 x 24 in)", "1", "cut to 300 x 140 mm: the carriage plate (fits 305 x 305 with 5 mm to spare); plywood 12 mm is the cheap alternative", "SIMUL_RAIL.md s12 row 7 (B08Z8DYVWL)", "20"),
    ("STS3215 12 V servo (the arm's own type), with horn", "1", "the 7th ID on the arm's Feetech bus; check it is the 1:345 12 V version", "SIMUL_RAIL.md 3g (listing about $25)", "25"),
    ("GT2 60-tooth pulley, 8 mm bore, for 6 mm belt", "1", "38.2 mm pitch diameter, 120 mm of belt per turn; grub screw on the printed hub's flat", "NOT sourced", "8"),
    ("GT2 idler pulleys 16 mm OD (toothless) with bearing, 5 mm bore", "2", "with M5 shafts", "SIMUL_RAIL.md s12 row 11 (B07J4JC2N7)", "6"),
    ("GT2 6 mm belt, 5 m", "1", "about 2.9 m used (beam 2.62 m + the S-bend); the belt cannot be joined", "SIMUL_RAIL.md s12 row 12 (B0GWSJQR6L)", "12"),
    ("Aluminium flat bar 20 x 3 mm, 0.4 m (belt anchor bars, chain riser)", "1", "anchor bars 2 x 130 mm; riser 15 x 3 x 60 mm; chain-end plate", "hardware store", "6"),
    ("Rubber bumpers 10 mm + M5 x 30 bolts (hard stops)", "4 + 4", "both beams, both ends: the plate edge hits them (homing stops here)", "any", "6"),
    ("igus energy chain 09.10.028.0 (or E2.15.10.028.0): inner 10 wide x 15 (14.4) high, R28, openable along the outer radius", "1 set", "about 2.4 m = 120 to 160 links (pitch not on the page): 09.10.028.0 EUR 0.76 per link, E2.15.10.028.0 EUR 0.50 per link; max cable OD 13 / 12.5 mm", "igus.eu/product/series-09 and series-E2-15 (text only: outer size, pitch, centre-line vs inner R are in the CAD at igus-cad.com: check before ordering). NOT SparkFun ROB-13207 (R20, 22 mm outer)", "90"),
    ("DRAG-CHAIN-RATED cables, outer diameter 3.7 mm or less, rated dynamic bend radius 7.5 x OD or less at 1 million cycles or more: servo bus 3-core 0.14 to 0.25 mm2, 12 V pair 2 x 0.5 mm2, USB 2.0 for the wrist camera (3.5 m each)", "1 + 1 + 1", "candidate families (igus chainflex, Lapp OLFLEX FD, Alpha Wire): NOT verified. USB 2.0 is the hard one: typical drag-rated USB cables are 4.5 to 6 mm OD; a 3.7 mm one must be found or flex-tested (page 6.2a)", "online", "30"),
    ("12 V 3 A DC supply (5.5 x 2.1 mm plug) for the rail servo only + 3-way servo-bus splitter (connector family: check) + pin extractor / heat-shrink", "1 + 1", "own supply for servo 7. WARNING: a stock splitter passes V+ straight through and would tie the two 12 V supplies together: servo 7's branch must be SIGNAL + GND ONLY (remove its V+ pin, or use a power-injection board) and be meter-checked before power (page 6.5b)", "hardware / online", "10"),
    ("M4 x 16 bolts + nylon-lock nuts + washers (idler brackets, cradle)", "10", "M4 assortment; the cradle uses M3 x 12 x 4", "any", "4"),
    ("Deck screws #8 x 2-1/2 in, countersunk", "250", "planks to cross rails: 14 x 8 x 2 = 224, plus spares", "hardware store", "(deck)"),
    ("Plastic or brass shims 0.5 mm and 0.1 mm; zip ties, spiral cable wrap", "1 set", "under brackets (flatness); strain relief", "any", "8"),
]
DECK_COST = 110
MAKE = [
    ("2x4 lumber, 10 ft (actual 38 x 89 x 3048 mm), straight, kiln-dried", "18", "14 planks laid flat across the width + 4 boards for 8 cross rails (2 rails of 1246 mm from each)", "cut list below"),
    ("Cross rails, 2x4 on edge, 1246 mm", "8", "under the planks, pitch about 419 mm (first at x = 59 mm, last at x = 2989 mm)", "saw"),
    ("Beam pieces, 2040, 1000 / 1000 / 620 mm", "6", "line +y: 620 + 1000 + 1000 (joints at x = 834, 1834); line -y: 1000 + 1000 + 620 (joints at x = 1214, 2214): staggered by 380 mm. Cut two 1000 mm bars to 620 mm", "hacksaw or cut-to-length service, deburr, file the ends square"),
    ("Carriage plate 300 x 140 x 6 mm, 6061", "1", "18 wheel holes (5.5 mm) at y = +-38, 4 base-lug holes, servo and cradle holes: drawing on page 3.1", "saw, drill, deburr (no CNC)"),
    ("Belt anchor bars, flat bar 20 x 3 mm, 130 mm", "2", "across the two beam tops at both ends, one M5 hole each end, belt clamp hanging in the middle (y = +17)", "saw, drill"),
    ("Chain riser and fixed-end plate, flat bar 15 x 3 mm", "2", "riser 60 mm from the plate's front edge down to the chain end; plate 24 x 24 x 4 with 2 M5 holes 20 mm apart under the chain's fixed end (x = 500, y = -25.5)", "saw, drill, file"),
    ("Printed (PLA, X1C or MK3S+, all under 62 mm): servo_cradle x1, pulley_hub x1, belt_clamp x2, idler_bracket x2", "6", "hardware/simul_rail/stl/*.stl (parts_check.json: watertight, fit both beds). servo_cradle and pulley_hub are NEW and use PLACEHOLDER hole patterns: measure the servo and horn first", "printer"),
]
LUMBER_CUT = [("A", "plank", "14", "3048 mm (full board)", "none"), ("B", "cross rail", "8", "1246 mm", "4 boards, 2 pieces each (2 x 1246 = 2492; 556 mm left over each)")]
TOOLS = [
    ("Tape measure + steel rule 300 mm", "marking, check dimensions"), ("Framing square or combination square", "square marks and square ends"),
    ("Chalk line or taut string, pencil, fine marker", "centre line and bracket marks"), ("Aluminium or steel straightedge, 1.5 to 2 m (or a 2 m level)", "deck flatness, beam inner faces"),
    ("Feeler gauges 0.02 to 1 mm", "joints and under brackets"), ("Dial indicator 0.01 mm with magnetic base", "bench test, roll test, repeatability"),
    ("Spring scale or luggage scale to 50 N, 0.5 m stick, 2 kg weight", "wheel stiffness bench test (0.7)"), ("1 m level (and a phone level app)", "beams level"),
    ("Cordless drill / driver + brad-point bits 3, 5.5, 7, 11 mm + countersink", "pilot holes, plate holes"), ("Depth stop collar (or masking tape flag)", "insert holes"),
    ("Hex key set 2, 2.5, 3, 4, 5 mm", "M3 to M5 screws and the hex sockets of the inserts"), ("6+ clamps (F or C)", "holding the plate, straightedge"),
    ("Hand saw or circular saw (2x4), hacksaw or mitre saw with a non-ferrous blade", "lumber, beams, plate, flat bar"), ("Files, deburring tool, 400-grit on a flat block", "deburr cut ends, dress joints"),
    ("Hand plane or random-orbit sander", "flatten deck high spots"), ("Small screwdrivers, side cutters, wire strippers, crimper", "bus cable and 12 V wiring"),
    ("Multimeter", "continuity, 12 V check"), ("3D printer (X1C or MK3S+), PLA", "6 small parts"), ("Computer with the repo and a USB-serial adapter (the arm's)", "servo ID, driver, homing")]
LOADS_NOTE = ("Loads: the wheels clamp the carriage between the beams, so the arm's roll moment (15 N.m swing, 29 N.m stall: docs/SIMUL_RAIL.md 3f) is a vertical couple of about 250 N over the 120 mm beam spacing taken by the wheels, not by the deck. "
              "Deck mass about 85 kg (14 planks 69 kg + 8 cross rails 16 kg, pine at 480 kg/m3: estimate): rest it on supports under every cross-rail end and in the middle (trestles or legs).")
DEPENDS = {
    "independent": ["deck lumber, cutting, flattening (bag 1)", "beam line, inserts, beams, joints, straightness (bags 1, 2)", "wheels, plate, bench test (bags 0.7, 3, 4)", "servo, pulley, belt, hard stops (bag 5)", "wiring, homing, repeatability test (bags 6, 7)"],
    "depends": ["where the BOARDS sit relative to the beam line: station positions are NOT final (#345, #315). The plate is 140 mm wide (70 mm each side) and the beams' outer faces (with the 3 mm joint plates) are at 73 mm: the near edge of every board must be at least 75 mm from the beam line. NOTHING else sticks out: the brackets' feet point into the gap and the cable chain is in the gap between the beams",
                "the cable route is a 10 x 15 R28 mini chain in the gap (page 6.2a): the igus chain's outer height (29 mm or less) and whether R28 is the centre-line or inner radius (from its drawing), a drag-rated USB cable of 3.7 mm OD or less, and the cycle life (about 5 x 10^4 moves) are OPEN",
                "plate top height 62 mm above the deck (same as option B) keeps the arm base height; a sim reach check for A has not been run",
                "how the arm base is held to the carriage plate (#61, T11): the 4 M5 base holes come from the repo's plate file; the hold-down is PROVISIONAL; drill them LAST"],
}
def cost_rows():
    tot = sum(int(r[4]) for r in BUY if r[4].isdigit()); return tot
