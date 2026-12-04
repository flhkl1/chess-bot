"""Single source of text for the rail build manual: BOM, tools, inserts and the fastener tally.
Used by rail_pages.py (PNG pages) and md_build.py (docs/SIMUL_RAIL_BUILD.md).  No prices (the user buys; nothing is ordered here)."""

DRAFT = ("DRAFT: not final, not verified on hardware. Open items: far-corner station positions (#345, #315), wheel bench test (#229), "
         "arm base hold-down on the carriage (#61), and the spring fix.")

INSERT_ASSUMPTION = (
    "ASSUMPTION (please confirm): the ATHYUTH 121-piece kit of zinc-plated steel, hex-socket, flanged screw-in threaded inserts for wood "
    "(M4x10 x30, M5x10 x30, M6x10 x20, M6x15 x15, M8x15 x10, M8x20 x10, M10x25 x6). The listing and its drawings were not opened here, "
    "so the pilot-hole sizes below are typical values for this kind of insert in softwood. TEST EVERY SIZE ON A SCRAP OF THE SAME 2x4 FIRST.")

# size: (counts, typical outer thread dia mm (assumed), pilot hole mm in softwood (assumed), Allen key mm (assumed, measure the socket), used for)
INSERTS = [
    ("M4x10", 30, "7.0", "6.0", "3", "controller box feet (4); spares"),
    ("M5x10", 30, "8.0", "7.0", "4", "chain tray (6); PSU bracket (4); spares"),
    ("M6x10", 20, "10.0", "8.5", "5", "not used (spares)"),
    ("M6x15", 15, "10.0", "8.5", "5", "not used (spares)"),
    ("M8x15", 10, "12.5", "11.0", "6", "2 of the 12 bracket inserts (the ones nearest the deck ends); 8 spare"),
    ("M8x20", 10, "12.5", "11.0", "6", "10 of the 12 bracket inserts (all of them used)"),
    ("M10x25", 6, "15.0", "13.5", "8", "not used (spares)"),
]
INSERT_NOTES = [
    "Pilot hole depth = insert length + 2 mm; tape a flag on the bit as a depth stop. Drill square (guide block or drill stand).",
    "Edge distance in the 38 x 89 mm plank face: keep every insert centre at least 2 x its outer diameter from a plank edge (M8: 25 mm) and at least 40 mm from a plank end. The bracket marks are 57 mm from the beam axis, which is 12.5 mm off the middle of the 89 mm plank and 32 mm from the nearest plank edge: OK.",
    "M8x20 is 20 mm long in a 38 mm plank: 18 mm of wood stays under it. Do not use the M10 or the long inserts on the planks (plank is only 38 mm).",
    "Screw in with the hex key until the flange sits flat on the surface; stop when it seats (do not crush the flange into the fibre). If it spins without biting (hole too big), glue it with epoxy or move to the next size down.",
    "Pull-out in pine is not published for these inserts; the design needs far less than the assumed capacity (about 60 N per bracket, 12 brackets, SF about 15 on an assumed 1 kN), see section 'Loads'. Test one insert by hanging 20 kg from a bolt before relying on them.",
]

# BUY list: item, qty, spec, where in docs/SIMUL_RAIL.md section 12 (source row) / note
BUY = [
    ("MGN15H linear guide kit, 1500 mm rail + 1 MGN15H block", "4", "unbranded ZF-class kits are what section 12 row 1 lists; 15 mm rail, MGN15H block 32 x 58.8 x 16 mm, M3 mounting pattern 25 x 25 mm", "SIMUL_RAIL.md s12 row 1 (B09KRJP69G); 4 kits = 4 rails + 4 blocks; two rails are cut to 960 mm"),
    ("4080 T-slot aluminium, 8 mm slot, ONE closed face, 1500 mm", "2", "80 x 40 mm profile; closed face goes on the underside so both top slots stay open; section data (Ix) not in the listing: ask or measure", "s12 row 2 (B0CSG9CHKF); each cut to 1310 mm"),
    ("M8 slot T-nuts + M8 button / socket bolts, hardware kit for 4040/4080", "1 kit (120 pcs)", "need: 12 + 8 = 20 T-nuts M8 (brackets + joint plates), 20 bolts M8x16", "s12 row 4 (B0FPFKV5M4)"),
    ("M3 slot T-nuts for an 8 mm slot", "100", "rail screws, one per 60 mm hole: 82, plus spares", "not sourced; check they fit an 8 mm slot"),
    ("M3x10 socket / button head screws, stainless", "120", "82 rail screws + 16 block screws + spares; MGN15 rail holes take M3 with a 6 mm counterbore", "any M3 assortment"),
    ("40 x 40 mm L-brackets for 40-series profile (3-4 mm steel or cast), 8.5 mm holes", "12", "one T-nut M8 on the beam side and one M8 bolt into the insert on the deck side", "NOT sourced (hardware or online); thickness 3 mm minimum"),
    ("Straight joining plate for 40-series (side face), 4 holes", "2", "joint of the two beam halves at x = 1524 mm", "NOT sourced"),
    ("6061 aluminium plate, 1/4 in (6.35 mm), 12 x 12 in", "1", "cut to 300 x 110 mm: the carriage plate (fits the 305 x 305 plate with 5 mm to spare in one direction)", "s12 row 7 (B08Z8DYVWL)"),
    ("NEMA17 stepper 17HS19-2004S1, 59 N.cm, 2 A, 48 mm", "1 (pack of 3)", "seller specs", "s12 row 8 (B0B76CKYW2)"),
    ("Controller BIGTREETECH SKR Mini E3 V3.0 (TMC2209 UART)", "1", "check it is the V3.0 revision; flashes by SD card", "s12 row 9 (B0DFH6HDJ4); not in the repo before this manual: proposed here"),
    ("GT2 20T drive pulley, 5 mm bore, for 6 mm belt", "1 pack", "grub screw on the shaft flat", "s12 row 10 (B0G49YW1V3)"),
    ("GT2 20T idler pulleys with bearing, 5 mm bore, for 6 mm belt", "1 pack", "2 used, with M5 shafts", "s12 row 11 (B07J4JC2N7)"),
    ("GT2 6 mm belt, 5 m kit", "1 (2nd is a spare)", "needed about 2.8 m (beam 2.62 m + path on the carriage); the belt cannot be joined", "s12 row 12 (B0GWSJQR6L)"),
    ("KW12-3 roller micro switches (SPDT)", "1 pack (10)", "2 used, wired normally-closed", "s12 row 13 (B07X142VGC)"),
    ("Drag chain 15 x 30 mm, openable, 1 m", "2", "about 1.5 m used; check 'openable'", "s12 row 14 (B07M7WNHPF)"),
    ("24 V 10 A power supply (stepper + controller)", "1", "needs a fused mains inlet and a cover; the arm keeps its own 12 V supply", "s12 row 15 (B078RYWZMH)"),
    ("Aluminium flat bar 40 x 3 mm, 1.5 m (chain tray)", "1", "hardware store", "not sourced"),
    ("Aluminium angle 25 x 25 x 3 mm (belt posts), 0.3 m", "1", "2 posts of 60 mm", "not sourced"),
    ("M5x30 bolts + nylon-lock nuts + washers (idler shafts)", "2 + extras", "M5 assortment", "any"),
    ("M4x16 bolts + nylon-lock nuts + washers (motor mount slots, idler brackets)", "10", "M4 assortment", "any"),
    ("Deck screws #8 x 2-1/2 in, countersunk", "250", "planks to cross rails: 14 x 8 x 2 = 224, plus spares", "hardware store"),
    ("22 AWG stranded wire, 4-core (motor) + 2-core x 2 (switches); JST/Dupont crimp connectors", "3 m each", "crimp tool needed", "hardware / online"),
    ("5 A fuse + holder, mains switch, spiral cable wrap, zip ties, adhesive cable clips", "1 set", "", "any"),
    ("Rubber bump stops (10 mm), 2", "2", "beyond the end switches", "any"),
    ("Plastic or brass shims 0.5 mm and 0.1 mm", "1 pack", "under brackets (flatness)", "any"),
]

MAKE = [
    ("2x4 lumber, 10 ft (actual 38 x 89 x 3048 mm), straight, kiln-dried", "18", "14 planks laid flat across the width + 4 boards for 8 cross rails (2 rails of 1246 mm from each)", "cut list below"),
    ("Cross rails, 2x4 on edge, 1246 mm", "8", "under the planks, pitch about 419 mm (first at x = 59 mm, last at x = 2989 mm)", "saw"),
    ("Beam halves, 4080, 1310 mm", "2", "from the two 1500 mm bars (190 mm left over each); joint at the deck centre (x = 1524 mm)", "hacksaw or cut-to-length service, deburr"),
    ("MGN15 rail pieces", "4", "line A: 1500 + 960 mm, line B: 960 + 1500 mm (joints at x = 1794 and 1254 mm; 270 mm from the beam joint, 540 mm from each other); the 960 pieces are cut from two kits", "hacksaw / abrasive cut-off, deburr, file the end square"),
    ("Carriage plate 300 x 110 x 6 mm, 6061", "1", "drilling: 16 x M3 clearance (3.4 mm) on four 25 x 25 mm patterns, 4 x M5 (5.5 mm) for the arm base, the motor and idler holes drilled through the printed parts; see page 4.1", "saw, drill, deburr (no CNC)"),
    ("Chain tray, flat bar 40 x 3 mm, 1250 mm", "1", "screwed to 6 M5 inserts in the deck, +y side", "saw, drill"),
    ("Belt posts, angle 25 x 25 x 3 mm, 60 mm", "2", "bolted into the beam's side slot at both ends", "saw, drill"),
    ("Printed (PLA, X1C or MK3S+, all well under 120 mm): motor_mount x1, belt_clamp x2, idler_bracket x2, endstop_flag x2", "7", "hardware/simul_rail/stl/*.stl (parts_check.json: watertight, fit both beds)", "printer"),
]

LUMBER_CUT = [
    ("A", "plank", "14", "3048 mm (full board)", "none"),
    ("B", "cross rail", "8", "1246 mm", "4 boards, 2 pieces each (2 x 1246 = 2492; 556 mm left over each)"),
]

TOOLS = [
    ("Tape measure + steel rule 300 mm", "marking, check dimensions"),
    ("Framing square or combination square", "square marks and square ends"),
    ("Chalk line or taut string, pencil, fine marker", "centre line and bracket marks"),
    ("Aluminium or steel straightedge, 1.5 to 2 m (or a 2 m level)", "deck flatness and beam straightness"),
    ("Feeler gauges 0.02 to 1 mm", "gaps at joints and under brackets"),
    ("Dial indicator 0.01 mm with magnetic base", "rail parallelism and repeatability test"),
    ("1 m level (and a phone level app)", "beam level"),
    ("Cordless drill / driver + brad-point bits 3, 4.5, 8.5, 11 mm + countersink", "pilot holes, plate holes"),
    ("Depth stop collar (or masking tape flag)", "insert holes"),
    ("Hex key set 2, 2.5, 3, 4, 5, 6 mm (and 8 mm)", "M3 to M8 screws and the hex sockets of the inserts"),
    ("6+ clamps (F or C)", "holding rails, straightedge, plate"),
    ("Hand saw or circular saw (2x4), hacksaw or mitre saw with a non-ferrous blade (aluminium)", "cut lumber, beam, rails"),
    ("Files, deburring tool, 400-grit on a flat block", "deburr cut ends, dress joints"),
    ("Hand plane or random-orbit sander", "flatten deck high spots"),
    ("Small screwdrivers, side cutters, wire strippers, crimper", "electronics"),
    ("Multimeter", "continuity, supply check, switch check"),
    ("Soldering iron (optional)", "only if you join wires"),
    ("3D printer (X1C or MK3S+), PLA", "7 small parts"),
    ("Computer + SD card + USB cable", "flash Marlin, send G-code"),
    ("Phone app 'guitar tuner' or a spring scale (optional)", "belt tension check"),
]

LOADS_NOTE = ("Loads (from docs/SIMUL_RAIL.md 3f and 4.4): fault envelope 37.4 N.m about the rail axis; roll couple about 288 N per side over a 130 mm stance; "
              "with 6 brackets per side that is about 50 N per bracket. Deck mass about 85 kg (14 planks 69 kg + 8 cross rails 16 kg, pine at 480 kg/m3: estimate): sliding SF and tip SF are far above 2 for a deck this heavy; still, "
              "it needs to rest on supports under every cross rail end and in the middle (trestles or legs).")

DEPENDS = {
    "independent": ["deck lumber, cutting, flattening (bag 1)", "marking, drilling, inserts (bag 1)", "beam and brackets, straightness (bag 2)", "rails, parallelism, joints (bag 3)",
                    "carriage plate (blocks pattern), blocks (bag 4)", "motor, belt, endstops (bag 5)", "controller, wiring, first power-on, homing, repeatability test (bags 6, 7)"],
    "depends": ["where the BOARDS sit relative to the beam: station positions are NOT final (#345, #315); the manual only fixes the beam line and the 80 to 100 mm pan-axis distance",
                "the chain lane on the +y side needs boards whose near edge is at least 75 mm from the beam centre line (the pan axis is 100 mm from the playing area: OK; at 80 mm the lane would not fit)",
                "how the arm base is held to the carriage plate (#61, T11): the 4 M5 base holes are drawn from the repo's plate file; the hold-down is PROVISIONAL",
                "the carriage plate hole pattern if the station work changes the plate; drill the base holes LAST"],
}
