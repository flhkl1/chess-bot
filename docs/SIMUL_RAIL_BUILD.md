> **Superseded for the build by docs/SIMUL_BUILD_GUIDE.md (#591, tracked in #593); this doc is history.**

# Simul rail on a 2x4 deck: build manual, option A (V-wheels) (DRAFT)

> **DRAFT, not final, not verified on hardware.** DRAFT: not final, not verified on hardware. Open: wheel bench test (#229), station positions (#345, #315), cable route (mini chain in the gap), arm base hold-down on the carriage (#61), servo mount hole pattern, 12 V supply headroom.

**Decision 2026-12-04 (user): option A, wheels and aluminium V-slot, it is cheaper.** (It is also the lean B-wood choice of 2026-11-23, conditional on the wheel bench test #229 that has never been run.) This manual builds A: two 2040 V-slot beams on top of the deck, a 300 x 140 plate on 18 V-wheels, an STS3215 servo and a GT2 belt, hard-stop homing. Option B (MGN15H rails) is kept as a short appendix and as the fallback. Every page is a picture first; the PNG pages are in `hardware/simul_rail/manual/pages/` (index: `manifest.json`, one PDF). The stiffness model is `hardware/simul_rail/tools/wheel_roll_model.py`; the design reasons are in [`SIMUL_RAIL.md`](SIMUL_RAIL.md) (3f, 3g, 3h).

![cover](../hardware/simul_rail/manual/pages/cover.png)

## Result first: stiffness and cost

- **Stiffness, conditional on the per-wheel stiffness k (unknown, measured by the bench test): K = N x k x Lc^2 with N = 18 wheels, Lc = 50 mm, sideways preload per wheel set by the bench test (default 40 N). At rest the layout passes 7,500 N.m/rad if k is at least 0.17 N/um; the PASS LINE is 0.22 (30 percent margin).** At the doc's assumed 0.03 / 0.1 / 0.2 N/um it gives 1,350 / 4,500 / 9,000 N.m/rad (tip shift for a 15 N.m swing 5.6 / 1.7 / 0.8 mm): it passes only in the upper part of the doc's range. Rough estimates of the real k are 0.2 to 0.6 N/um (Hertz contact about 3 N/um; M5 axle 0.69 N/um sideways; V-slot wall unknown). **Nothing here proves it: the bench test (pages 0.7, 0.7b, about $40, BEFORE the full order) is the go/no-go.**
- **Why this layout** (cheapest first): beams 120 mm apart instead of 90 (lever x1.8), 9 wheels per beam instead of 4 (x2.25), every wheel pressed sideways into the V-groove of the beam's inner face by an eccentric spacer so that all wheels stay engaged on both beams (pinch layout), 8.8 steel M5 axles with a 15 mm standoff. Not possible: a wider plate (the boards), 12 wheels per beam (the arm base lugs). Rows below.
- **Cost (estimates): option A about $400 for the parts + $ 110 deck = about $510** (before this design the doc and the first draft said about $260 + $110; more wheels, 120 mm beams, the chain and the long bus cable add about $45). Option B about $600 + $110. Fallback if the bench test fails: MGN15H rails in A's beams, about +$240.
- **Preload (free body, corrected 2026-12-04):** a wheel pressed sideways with P into the 90 degree groove holds a vertical force of either sign up to P; all 18 wheels share the roll couple (F = M / (18 x 0.05) each). The near-side flank unloads first: **M_u = 0.9 P - 1.85 N.m = 25.1 (30 N), 29.6 (35 N), 34.1 (40 N), 52.1 N.m (60 N)** (the first draft counted 9 wheels and was wrong). **Chosen default 40 N: the 15 N.m swing at 44 percent of M_u, the 29 N.m stall at 85 percent, K retains about 98 percent at the swing (Hertz load^(1/3) scaling, an assumption), rolling friction about 7 N of the servo's 51 N continuous.** 35 N is the floor (stall 98 percent); 30 N puts the swing at 60 percent and the stall past unload (115 percent, K 64 percent). Below 35 N use k of 0.33 as the pass line.
### Roll stiffness table (`wheel_roll_model.py`; the doc's rows are reproduced first)

| layout | wheels N | K at k = 0.03 | 0.1 | 0.2 | 0.5 N/um | k needed for 7,500 |
|---|---|---|---|---|---|---|
| A0  doc: 8 top wheels + 4 hold-down, L 55 (counted as 4 per side) | 8 | 363 | 1,210 | 2,420 | 6,050 | 0.62 N/um |
| A1  4 per beam, L 60 | 8 | 600 | 2,000 | 4,000 | 10,000 | 0.375 N/um |
| A2  6 per beam, L 60 | 12 | 900 | 3,000 | 6,000 | 15,000 | 0.25 N/um |
| A3  9 per beam, L 60  <- chosen | 18 | 1,350 | 4,500 | 9,000 | 22,500 | 0.167 N/um |
| A4  9 per beam, L 65 (plate 150 wide) | 18 | 1,634 | 5,445 | 10,890 | 27,225 | 0.138 N/um |
| A5  12 per beam, L 60 (does not fit the 300 mm plate with the base lugs) | 24 | 1,800 | 6,000 | 12,000 | 30,000 | 0.125 N/um |

The doc's convention counts only the wheels on the compressed side; the pinch layout counts all of them (preload keeps both beams engaged). In the doc's convention the chosen layout needs k of at least 0.33 N/um. The wheel-stiffness assumption is therefore the whole story: **the bench test measures it**.

### Bench test (page 0.7): a short piece plus 4 wheels first

Two 380 mm offcuts of the beam order 100 mm apart, a 160 x 140 plywood plate (0.5 kg) with 4 solid-polycarbonate wheels (52 mm apart, y = +-38). **Test two preloads, 30 and 60 N, three loads each** (a 40 N check at the 44 percent load if 30 fails and 60 passes). The rig's unload moment is 0.2 P - 0.25 N.m (5.75 / 7.75 / 11.76 N.m at 30 / 40 / 60 N; set the preload by it: weight on the 0.5 m stick until a far-side wheel lets paper under or the dial jumps, +-15 percent). Load at **25 / 44 / 75 percent of it** (44 percent is the real swing fraction at 40 N): 30 N: 0.29 / 0.52 / 0.88 kg; 40 N: 0.40 / 0.70 / 1.19 kg; 60 N: 0.60 / 1.05 / 1.80 kg at the 0.5 m tip. Secant K4 = M / theta, k = K4 / (4 Lc^2). **PASS at a preload: tip shift at the 44 percent load at or under 0.58 / 0.78 / 1.18 mm (30 / 40 / 60 N; k at least 0.22) AND the 75 percent secant within 25 percent of the 25 percent one (no softening). Marginal up to 0.74 / 1.00 / 1.52 mm (k 0.17). Fail beyond, or softening.** Choose the lightest preload that passes, not under 35 N; if 60 N fails, MGN15H rails in the same beams. Full layout K = 4.5 x K4.

**Creep (page 0.7b):** solid polycarbonate wheels (assumption: creeps less than Delrin/POM; no datasheet compared; PC wheels are less common, +$10 estimated); lighter preload also means less creep. 24 h HOLD at the CHOSEN preload, then re-measure the unload weight (more than 10 percent lower = preload loss) and the 44 percent point (k still 0.22 or more), and check for flat spots. Real carriage: eccentric re-tension check every 100 games (about 4 days at 25 games per day) and after more than 3 days parked; nudge the carriage 25 mm (a third of a wheel turn) after each day; unload-weight test once a month.

![bench](../hardware/simul_rail/manual/pages/0_7.png)

![bench hold](../hardware/simul_rail/manual/pages/0_7b.png)

## What is fixed and what is not

**Does not depend on the station positions:** deck lumber, cutting, flattening (bag 1); beam line, inserts, beams, joints, straightness (bags 1, 2); wheels, plate, bench test (bags 0.7, 3, 4); servo, pulley, belt, hard stops (bag 5); wiring, homing, repeatability test (bags 6, 7).

**Depends on them (open: #345, #315, #61):** where the BOARDS sit relative to the beam line: station positions are NOT final (#345, #315). The plate is 140 mm wide (70 mm each side) and the beams' outer faces (with the 3 mm joint plates) are at 73 mm: the near edge of every board must be at least 75 mm from the beam line. NOTHING else sticks out: the brackets' feet point into the gap and the cable chain is in the gap between the beams; the cable route is a 10 x 15 R28 mini chain in the gap (page 6.2a): the igus chain's outer height (29 mm or less) and whether R28 is the centre-line or inner radius (from its drawing), a drag-rated USB cable of 3.7 mm OD or less, and the cycle life (about 5 x 10^4 moves) are OPEN; plate top height 62 mm above the deck (same as option B) keeps the arm base height; a sim reach check for A has not been run; how the arm base is held to the carriage plate (#61, T11): the 4 M5 base holes come from the repo's plate file; the hold-down is PROVISIONAL; drill them LAST.

### Station impact: none beyond the plate (corrected 2026-12-04)

The plate is 140 mm wide and the beams' outer faces (with the 3 mm joint plates) are at 73 mm, so every board's near edge must be at least **75 mm** from the beam line. **Nothing else sticks out on the boards' side:** the L-brackets sit on the INNER lower slot with their feet pointing into the gap (the first draft had them outside, which would have needed 92 mm), and the cable chain is no longer beside the beams (the first draft's lane needed 112 mm; the boards do NOT move 37 mm). **Cable route:** igus energy chain **09.10.028.0** (inner 10 wide x 15 high, R28, openable along the outer radius, max cable OD 13 mm, EUR 38 per 50 links = EUR 0.76 per link; https://www.igus.eu/product/series-09) or **E2.15.10.028.0** (inner 10 x 14.4, R28, EUR 0.50 per link; https://www.igus.eu/product/series-E2-15) lying FLAT on the deck BETWEEN the beams at y = -20: ground run from a fixed end at x = 500 forward under the plate (top z = 22 assumed; the pulley and hub are at z 32 and up: 10 mm margin; the wheel nuts, z 22 and up, are at |y| 33.5 and more, 6 mm beside the chain in plan), the bend ahead of the plate, the moving run back to the plate's front edge at z 56 to 78 (centre-line R28). **Not confirmed (drawing/CAD only, not on the product pages):** outer height (assumed 22 = hi + walls) and width (15), the link pitch (2.4 m is about 120 to 160 links, EUR 60 to 120), and whether R28 is the centre line or the inner radius (then the stack is about 94 mm and the plate-front bracket stands 16 mm above the plate edge). Budget: 29 mm tall or less, 60 mm wide or less. Not SparkFun ROB-13207 (R20, 22 mm outer width). The 15 x 30 chain does not fit (71 mm bend). No ramps. Rejected: -y side only, a carrier over the beams, a festoon from above. **Flex life (page 6.2a):** about 4.5 x 10^4 carriage moves in 1000 games, design 10^5 cycles; ordinary USB and 18 AWG cables fail in that duty; use DRAG-CHAIN-RATED cables (1 million cycles, dynamic radius at most 7.5 x OD): at R28 the OD must be 3.7 mm or less. The servo bus (2.5 to 3 mm) and the 12 V pair (3.4 to 3.8 mm) qualify; a USB 2.0 camera cable does not (typical 4.5 to 6 mm): find a 3.7 mm one or flex-test the real cable (2,000 cycles with the camera streaming, then 10^5 on a bench). Candidate cable families (igus chainflex, Lapp OLFLEX FD, Alpha Wire) are NOT verified. **Open:** the chain's outer size, pitch and R definition (from the igus drawing), a USB cable of 3.7 mm OD or less, the arm's sweep over the 78 to 94 mm loop ahead of the plate (reach agent).

![cable route](../hardware/simul_rail/manual/pages/6_2a.png)

### 12 V supply headroom (on paper, page 6.5, `tools/supply_budget.py`)

The arm's 12 V 5 A supply carries the arm (typical 3.1 A, far pose 3.4 A) plus the moving rail servo (0.23 A) at 67 to 73 percent: enough for typical use. It does not carry peaks: shoulder and elbow at the 80 percent overload latch draw about 5.5 A on their own, and a rail servo at its 600/1000 torque limit adds up to 1.7 A. **Decision: the rail servo gets its own 12 V 3 A supply (about $10)**, common ground via the bus, signal + GND only on the bus branch to servo 7; this also removes the cable drop (1.0 V on a 3.5 m 22 AWG pair at 2.7 A). Assumed, not measured: idle current, wrist/pan/roll/gripper loads, Kt = 2.94 N.m / 2.7 A; measure with the arm in the far pose (add to #400).

## Bag 0: parts, tools, inserts

### Buy (estimates in USD, nothing ordered)

| item | qty | spec | source / note | est. $ |
|---|---|---|---|---|
| 2040 V-slot aluminium, 1000 mm, black or silver, true V-slot (NOT T-slot) | 6 | 20 x 40 mm, V-slot grooves on all faces; 2 lines of 2.62 m = 3 pieces each | SIMUL_RAIL.md 3h (anguadar 6-pack, B0B9WYKGWZ); check V-slot | 70 |
| V-wheels, SOLID POLYCARBONATE (not Delrin/POM: creeps less, assumption), 24 mm, 625 bearing, 5 mm bore | 18 (+2 spare) | two 10-packs; check the groove is a V-slot wheel; PC wheels are less common than POM: availability and price unchecked (POM 10-pack is about $15) | SIMUL_RAIL.md 3h lists POM (Redrex 10-pack); PC: not sourced | 40 |
| Eccentric spacers, 5 mm bore, 6 mm high | 18 (+2 spare) | one 20-pack: the sideways preload of each wheel | SIMUL_RAIL.md 3h (B0HJ2J7HKC) | 8 |
| M5 x 60 bolts + nylon-lock nuts + washers | 18 | wheel axles; 8.8 steel or better (the axle sets the sideways stiffness) | hardware store | 10 |
| M5 spacers/standoffs 15 mm (plain, 5.5 bore) | 18 | between the eccentric and the wheel (plate underside 56 mm) | hardware store | 9 |
| 20 x 20 L-brackets (3 mm steel), 5.5 mm holes, foot cut to 15 mm | 18 | beam to deck, INNER lower slot, foot into the gap; one M5 T-nut + M5x10 bolt each (cut the 20 mm foot to 15 mm and chamfer it) | hardware or online | 12 |
| M5 slot T-nuts for a 6 mm slot + M5x10 bolts | 60 + 60 | brackets (18), joint plates (8), anchor bars (4), stops (8), chain end (2), spares | any V-slot hardware kit | 18 |
| Straight joining plates for 20-series (side face) | 4 | joints of the 3 pieces per beam line: outer upper slot | NOT sourced | 8 |
| 6061 aluminium plate 1/4 in (6.35 mm), 12 x 12 in (or 6 x 24 in) | 1 | cut to 300 x 140 mm: the carriage plate (fits 305 x 305 with 5 mm to spare); plywood 12 mm is the cheap alternative | SIMUL_RAIL.md s12 row 7 (B08Z8DYVWL) | 20 |
| STS3215 12 V servo (the arm's own type), with horn | 1 | the 7th ID on the arm's Feetech bus; check it is the 1:345 12 V version | SIMUL_RAIL.md 3g (listing about $25) | 25 |
| GT2 60-tooth pulley, 8 mm bore, for 6 mm belt | 1 | 38.2 mm pitch diameter, 120 mm of belt per turn; grub screw on the printed hub's flat | NOT sourced | 8 |
| GT2 idler pulleys 16 mm OD (toothless) with bearing, 5 mm bore | 2 | with M5 shafts | SIMUL_RAIL.md s12 row 11 (B07J4JC2N7) | 6 |
| GT2 6 mm belt, 5 m | 1 | about 2.9 m used (beam 2.62 m + the S-bend); the belt cannot be joined | SIMUL_RAIL.md s12 row 12 (B0GWSJQR6L) | 12 |
| Aluminium flat bar 20 x 3 mm, 0.4 m (belt anchor bars, chain riser) | 1 | anchor bars 2 x 130 mm; riser 15 x 3 x 60 mm; chain-end plate | hardware store | 6 |
| Rubber bumpers 10 mm + M5 x 30 bolts (hard stops) | 4 + 4 | both beams, both ends: the plate edge hits them (homing stops here) | any | 6 |
| igus energy chain 09.10.028.0 (or E2.15.10.028.0): inner 10 wide x 15 (14.4) high, R28, openable along the outer radius | 1 set | about 2.4 m = 120 to 160 links (pitch not on the page): 09.10.028.0 EUR 0.76 per link, E2.15.10.028.0 EUR 0.50 per link; max cable OD 13 / 12.5 mm | igus.eu/product/series-09 and series-E2-15 (text only: outer size, pitch, centre-line vs inner R are in the CAD at igus-cad.com: check before ordering). NOT SparkFun ROB-13207 (R20, 22 mm outer) | 90 |
| DRAG-CHAIN-RATED cables, outer diameter 3.7 mm or less, rated dynamic bend radius 7.5 x OD or less at 1 million cycles or more: servo bus 3-core 0.14 to 0.25 mm2, 12 V pair 2 x 0.5 mm2, USB 2.0 for the wrist camera (3.5 m each) | 1 + 1 + 1 | candidate families (igus chainflex, Lapp OLFLEX FD, Alpha Wire): NOT verified. USB 2.0 is the hard one: typical drag-rated USB cables are 4.5 to 6 mm OD; a 3.7 mm one must be found or flex-tested (page 6.2a) | online | 30 |
| 12 V 3 A DC supply (5.5 x 2.1 mm plug) for the rail servo only + 3-way servo-bus splitter (connector family: check) + pin extractor / heat-shrink | 1 + 1 | own supply for servo 7. WARNING: a stock splitter passes V+ straight through and would tie the two 12 V supplies together: servo 7's branch must be SIGNAL + GND ONLY (remove its V+ pin, or use a power-injection board) and be meter-checked before power (page 6.5b) | hardware / online | 10 |
| M4 x 16 bolts + nylon-lock nuts + washers (idler brackets, cradle) | 10 | M4 assortment; the cradle uses M3 x 12 x 4 | any | 4 |
| Deck screws #8 x 2-1/2 in, countersunk | 250 | planks to cross rails: 14 x 8 x 2 = 224, plus spares | hardware store | (deck) |
| Plastic or brass shims 0.5 mm and 0.1 mm; zip ties, spiral cable wrap | 1 set | under brackets (flatness); strain relief | any | 8 |
| **Total parts (no deck)** | | | | **400** |
| Deck: 18 x 2x4x10 ft, screws, shims | | | | 110 |

### Make

| item | qty | spec | how |
|---|---|---|---|
| 2x4 lumber, 10 ft (actual 38 x 89 x 3048 mm), straight, kiln-dried | 18 | 14 planks laid flat across the width + 4 boards for 8 cross rails (2 rails of 1246 mm from each) | cut list below |
| Cross rails, 2x4 on edge, 1246 mm | 8 | under the planks, pitch about 419 mm (first at x = 59 mm, last at x = 2989 mm) | saw |
| Beam pieces, 2040, 1000 / 1000 / 620 mm | 6 | line +y: 620 + 1000 + 1000 (joints at x = 834, 1834); line -y: 1000 + 1000 + 620 (joints at x = 1214, 2214): staggered by 380 mm. Cut two 1000 mm bars to 620 mm | hacksaw or cut-to-length service, deburr, file the ends square |
| Carriage plate 300 x 140 x 6 mm, 6061 | 1 | 18 wheel holes (5.5 mm) at y = +-38, 4 base-lug holes, servo and cradle holes: drawing on page 3.1 | saw, drill, deburr (no CNC) |
| Belt anchor bars, flat bar 20 x 3 mm, 130 mm | 2 | across the two beam tops at both ends, one M5 hole each end, belt clamp hanging in the middle (y = +17) | saw, drill |
| Chain riser and fixed-end plate, flat bar 15 x 3 mm | 2 | riser 60 mm from the plate's front edge down to the chain end; plate 24 x 24 x 4 with 2 M5 holes 20 mm apart under the chain's fixed end (x = 500, y = -25.5) | saw, drill, file |
| Printed (PLA, X1C or MK3S+, all under 62 mm): servo_cradle x1, pulley_hub x1, belt_clamp x2, idler_bracket x2 | 6 | hardware/simul_rail/stl/*.stl (parts_check.json: watertight, fit both beds). servo_cradle and pulley_hub are NEW and use PLACEHOLDER hole patterns: measure the servo and horn first | printer |

### Lumber cut list

| id | part | qty | length | from |
|---|---|---|---|---|
| A | plank | 14 | 3048 mm (full board) | none |
| B | cross rail | 8 | 1246 mm | 4 boards, 2 pieces each (2 x 1246 = 2492; 556 mm left over each) |

### Tools

| tool | used for |
|---|---|
| Tape measure + steel rule 300 mm | marking, check dimensions |
| Framing square or combination square | square marks and square ends |
| Chalk line or taut string, pencil, fine marker | centre line and bracket marks |
| Aluminium or steel straightedge, 1.5 to 2 m (or a 2 m level) | deck flatness, beam inner faces |
| Feeler gauges 0.02 to 1 mm | joints and under brackets |
| Dial indicator 0.01 mm with magnetic base | bench test, roll test, repeatability |
| Spring scale or luggage scale to 50 N, 0.5 m stick, 2 kg weight | wheel stiffness bench test (0.7) |
| 1 m level (and a phone level app) | beams level |
| Cordless drill / driver + brad-point bits 3, 5.5, 7, 11 mm + countersink | pilot holes, plate holes |
| Depth stop collar (or masking tape flag) | insert holes |
| Hex key set 2, 2.5, 3, 4, 5 mm | M3 to M5 screws and the hex sockets of the inserts |
| 6+ clamps (F or C) | holding the plate, straightedge |
| Hand saw or circular saw (2x4), hacksaw or mitre saw with a non-ferrous blade | lumber, beams, plate, flat bar |
| Files, deburring tool, 400-grit on a flat block | deburr cut ends, dress joints |
| Hand plane or random-orbit sander | flatten deck high spots |
| Small screwdrivers, side cutters, wire strippers, crimper | bus cable and 12 V wiring |
| Multimeter | continuity, 12 V check |
| 3D printer (X1C or MK3S+), PLA | 6 small parts |
| Computer with the repo and a USB-serial adapter (the arm's) | servo ID, driver, homing |

### Inserts (ATHYUTH 121-piece kit)

ASSUMPTION (please confirm): the ATHYUTH 121-piece kit of zinc-plated steel, hex-socket, flanged screw-in threaded inserts for wood (M4x10 x30, M5x10 x30, M6x10 x20, M6x15 x15, M8x15 x10, M8x20 x10, M10x25 x6). The listing and its drawings were not opened here, so the pilot-hole sizes below are typical values for this kind of insert in softwood. TEST EVERY SIZE ON A SCRAP OF THE SAME 2x4 FIRST.

| insert | in kit | outer thread dia (typical, mm) | pilot hole (typical, softwood, mm) | hex key (mm, measure) | used for |
|---|---|---|---|---|---|
| M4x10 | 30 | 7.0 | 6.0 | 3 | not used (spares) |
| M5x10 | 30 | 8.0 | 7.0 | 4 | 18 beam brackets (9 per beam, INNER side) + 2 chain end = 20; 10 spare |
| M6x10 | 20 | 10.0 | 8.5 | 5 | not used (spares) |
| M6x15 | 15 | 10.0 | 8.5 | 5 | not used (spares) |
| M8x15 | 10 | 12.5 | 11.0 | 6 | not used (spares) |
| M8x20 | 10 | 12.5 | 11.0 | 6 | not used (spares) |
| M10x25 | 6 | 15.0 | 13.5 | 8 | not used (spares) |

- Pilot hole depth = insert length + 2 mm (12 mm for M5x10); tape a flag on the bit as a depth stop. Drill square (guide block or drill stand).
- Edge distance in the 38 x 89 mm plank face: keep every insert centre at least 2 x its outer diameter from a plank edge (M5: 16 mm) and at least 40 mm from a plank end. The beam line is the SEAM between planks 6 and 7; the bracket inserts are 42 mm off it (inside the gap, under the bracket feet): 42 mm from the seam edge and 47 mm from the far edge of the plank: OK. The 2 chain-end inserts at y = -25.5 are 25.5 mm from the seam edge: OK.
- M5x10 is 10 mm long in a 38 mm plank: 26 mm of wood stays under it. Only the M5 size is used here: nothing structural hangs from the other sizes.
- Screw in with the 4 mm hex key until the flange sits flat; stop when it seats (do not crush the flange into the fibre). If it spins without biting (hole too big), glue it with epoxy or move to the next size down.
- Pull-out in pine is not published for these inserts. Load per bracket here is small (the beams are not loaded by the arm's roll: the wheels clamp the CARRIAGE between the beams; about 25 N per bracket at the 29 N.m stall). Test one insert by hanging 20 kg from an M5 bolt before relying on them.

Loads: the wheels clamp the carriage between the beams, so the arm's roll moment (15 N.m swing, 29 N.m stall: docs/SIMUL_RAIL.md 3f) is a vertical couple of about 250 N over the 120 mm beam spacing taken by the wheels, not by the deck. Deck mass about 85 kg (14 planks 69 kg + 8 cross rails 16 kg, pine at 480 kg/m3: estimate): rest it on supports under every cross-rail end and in the middle (trestles or legs).

## Steps

### 1.1: Pick straight boards

![1_1](../hardware/simul_rail/manual/pages/1_1.png)

### 1.1b: Cut list and screws

![1_1b](../hardware/simul_rail/manual/pages/1_1b.png)

## Bag 1: the 2x4 deck

### 1.2: Cross rails and planks

![1.2](../hardware/simul_rail/manual/pages/step_1_2.png)

**Planks flat on 8 cross rails on edge, 2 screws at every crossing.**

Parts: 14 x plank, 2x4x10 ft; 8 x cross rail, 1246 mm; 250 x deck screw #8 x 2-1/2 in.

- Planks flat, long side along the 3 m length, tight together; alternate which way the growth rings bow.
- 2 pre-drilled screws (#8 x 2-1/2 in) at every crossing, from the middle rail outward.
- Rest the deck on supports under every cross rail.

### 1.3: Flat enough

![1.3](../hardware/simul_rail/manual/pages/step_1_3.png)

**Straightedge across the planks: plane the high spots, 0.5 mm at most.**

Parts: 1 x straightedge 1.5 to 2 m; 1 x feeler gauges; 1 x hand plane or sander.

- Check every 400 mm along the two beam lines and across the 200 mm band between and beside them.
- The beams carry the straightness; the deck only has to be flat to about 0.5 mm under the beam feet (shims, page 2.3).
- Wood moves with humidity: look again after a week.

### 1.4: Mark the beam lines

![1.4](../hardware/simul_rail/manual/pages/step_1_4.png)

**Chalk the seam, the beam edges, then 18 + 2 insert marks.**

Parts: 1 x tape measure; 1 x combination square; 1 x chalk line, pencil.

- Beam line = the SEAM between planks 6 and 7. Beams at 60 mm either side: inner faces 100 mm apart, outer faces 140 mm. Nothing is marked outside the beams: the boards' side stays clear.
- Bracket marks 42 mm off the line (inside the gap, under the bracket feet) at x = 270, 590, 910, 1230, 1550, 1870, 2190, 2510, 2790 mm, both sides (18); chain-end marks at x = 490 and 510, y = -25.5 (2).
- Every mark at least 16 mm from a plank edge (the nearest is 42 mm) and 40 mm from a plank end.

### 1.5: Drill the pilot holes

![1.5](../hardware/simul_rail/manual/pages/step_1_5.png)

**Drill each mark square to the deck: 7 mm, 12 mm deep (test on scrap).**

Parts: 1 x drill + 7 mm brad-point bit; 1 x depth flag.

- Pilot hole 7 mm for the M5x10 inserts (typical for this kind of insert: test a scrap of the same 2x4 first), depth 12 mm.
- Tape a flag on the bit as a depth stop; drill square (guide block).
- 20 holes: 18 bracket marks, 2 chain-end marks.

### 1.6: Screw in the inserts

![1.6](../hardware/simul_rail/manual/pages/step_1_6.png)

**Hex key turns each insert in until its flange sits flat.**

Parts: 20 x M5x10 insert; 1 x hex key 4 mm.

- Hex key 4 mm (check the socket); stop when the flange touches, do not crush it.
- Hole too loose and the insert spins? Epoxy it or take the next size down.
- Proof test one: M5 bolt in, hang 20 kg: it must not move.

## Bag 2: the two beams

### 2.1: Brackets on the beam pieces

![2.1](../hardware/simul_rail/manual/pages/step_2_1.png)

**T-nut in the INNER lower slot, bracket on the inner face, foot into the gap.**

Parts: 6 x 2040 V-slot, 1000 / 620 mm; 18 x 20 x 20 L-bracket; 18 x M5 T-nut; 18 x M5x10 bolt.

- Slide an M5 T-nut into the INNER lower slot (z = 10 mm) from the end; the bracket's 20 mm upright leg lies against the inner face, its 15 mm foot points INTO the gap: nothing sticks out on the boards' side.
- 9 brackets per beam line: each of the three pieces takes the brackets that fall on it (marks on page 1.4). The wheels run in the UPPER inner slot (z = 30): the leg stops at z = 20, leave that slot clean.
- Joint plates go on the OUTER upper slot (page 2.2).

### 2.2: Join the pieces

![2.2](../hardware/simul_rail/manual/pages/step_2_2.png)

**One plate per joint, OUTER upper slot; inner faces flush to 0.05 mm.**

Parts: 4 x straight joining plate; 8 x M5 T-nut; 8 x M5x10 bolt; 1 x straightedge.

- File both end faces square. Lay a straightedge along the INNER faces and press both pieces against it while you tighten the plate: the wheels cross this joint 18 times per move.
- Check with a feeler on the inner face: step 0.05 mm or less, gap 0.1 mm or less.
- Joints: +y line at x = 1214 and 2214 mm, -y line at x = 834 and 1834 mm (staggered 380 mm: no joint pair across from each other).

### 2.3: Bolt down, shim, check the gap

![2.3](../hardware/simul_rail/manual/pages/step_2_3.png)

**Beams on the brackets: inner faces exactly 100 mm apart, straight, level.**

Parts: 1 x shims 0.5 / 0.1 mm; 1 x straightedge; 1 x level.

- Lay both lines on the marks, bracket feet over the inserts, M5x10 bolts finger-tight. Put a 100.0 mm gauge block (wood or aluminium) between the inner faces every 500 mm and tighten with the block in place.
- Straightedge on each inner face: 0.2 mm or less over any 1 m; level across both beam tops within 0.2 mm. Shim a bracket foot with 0.5 / 0.1 mm plastic where the feeler goes.
- Tighten from the middle outward in 3 passes; check the gap again at both ends (the wheel preload takes up 0.2 mm, no more).

## Bag 3: carriage plate and wheels

### 3.1: Make the carriage plate

![3.1](../hardware/simul_rail/manual/pages/3_1.png)

### 3.2: Wheels on the plate

![3.2](../hardware/simul_rail/manual/pages/step_3_2.png)

**Bolt, eccentric, standoff, wheel, nut: 18 times.**

Parts: 18 x V-wheel 24 mm; 18 x eccentric spacer; 18 x M5x60 + standoff + nut; 1 x plate 300 x 140.

- From the top: M5 bolt head, plate, eccentric spacer (6 mm, flat side out), standoff 15 mm, wheel (V groove outward), nylon-lock nut: wheel centre at z = 30 above the deck. The +y beam gets the +y row, the -y beam the -y row.
- Leave the nuts snug, not tight: the eccentric is set on the beams (page 4.2). The wheel must still turn freely by finger.
- Wheel axles are M5: that bolt's sideways stiffness is the first limit of the whole design (0.7 N/um at this height).

## Bag 4: carriage on the beams

### 4.1: Lower the carriage onto the beams

![4.1](../hardware/simul_rail/manual/pages/step_4_1.png)

**Lower the plate between the beams: 18 wheels into the grooves.**

Parts: 1 x carriage with 18 wheels.

- Back off all 18 eccentrics so that the wheels are 1 mm narrower than the gap. Lower the plate straight down between the beams; the wheel rims enter the side grooves (z = 30).
- Then turn each eccentric until its wheel just touches the groove; the plate must not touch the beam tops (16 mm clearance).
- Do this on the home end, where the stop posts are not yet fitted (page 6.1).

### 4.2: Preload the wheels

![4.2](../hardware/simul_rail/manual/pages/step_4_2.png)

**Turn each eccentric to a firm finger pinch, then lock the nut.**

Parts: 1 x hex key 3 mm, 8 mm spanner; 1 x dial indicator.

- Target the preload the bench test chose (default 40 N sideways per wheel: unload 34 N.m, swing at 44 percent, stall 85 percent): a wheel you can stop with one fingertip is too loose, one you cannot turn is too tight. Tighten the nut with the eccentric held still.
- Wheels in pairs across the carriage: adjust left and right of the same x together so the plate stays centred between the beams.
- Hold-down check: lift one side of the plate by hand: it must stay down and rock less than 0.2 mm.

### 4.3: Roll it over every joint

![4.3](../hardware/simul_rail/manual/pages/step_4_3.png)

**Push it along the whole beam: no click, no stiff spot.**

Parts: 1 x dial indicator.

- Move it by hand end to end twice. A click at a joint means a step larger than 0.05 mm: loosen that joint's plate, re-press against the straightedge (page 2.2).
- A stiff spot means a gap that is not 100.0 mm at that x: re-shim the brackets (page 2.3).
- Dial indicator on the plate edge, on the deck: the plate must not rise or sink more than 0.1 mm along the stroke.

## Bag 5: belt drive (STS3215)

### 5.0: Printed servo mount and pulley hub

![5.0](../hardware/simul_rail/manual/pages/5_0.png)

### 5.1: Servo and pulley hub

![5.1](../hardware/simul_rail/manual/pages/step_5_1.png)

**Cradle on the plate, servo in it, hub on the horn, 60T pulley on the stub.**

Parts: 1 x STS3215 servo; 1 x servo_cradle (printed); 1 x pulley_hub (printed); 1 x GT2 60T pulley.

- Print servo_cradle and pulley_hub FIRST and fit them to the real servo and horn: the pockets and the 4-hole pattern are PLACEHOLDERS (page 5.0).
- Cradle on the plate top with 4 x M3 x 12; servo in the pocket with its shaft through the plate hole, 2 zip ties; hub on the horn; pulley on the stub, grub screw on the flat.
- The servo gets ID 7 on the arm's bus before it goes on the plate (page 7.1).

### 5.2: Two idlers

![5.2](../hardware/simul_rail/manual/pages/step_5_2.png)

**Idler brackets under the plate, one each side of the pulley.**

Parts: 2 x idler bracket + 16 mm idler; 2 x M5 shaft + nut.

- Print idler_bracket x2. Bracket on the plate underside with 2 x M4 + nylon-lock nuts (drill through the printed part as the template); M5 shaft, idler pulley 16 mm OD.
- Idler A and B stand 32 mm either side of the 60T pulley, 14 mm off its line: the belt wraps the big pulley about 150 degrees (25 teeth, page 5.4).
- Belt level z = 36 mm (pulley z 32 to 40): below the beam tops (40) and the plate underside (56).

### 5.3: Anchor bars and belt clamps

![5.3](../hardware/simul_rail/manual/pages/step_5_3.png)

**A flat bar across the two beam tops at each end, a clamp under it at y = +17.**

Parts: 2 x anchor bar 20 x 3 x 130; 2 x belt clamp (printed); 1 x GT2 belt 6 mm, 2.9 m.

- Anchor bar 20 x 3 x 130 mm across both beam top slots (M5 T-nut each end), at x = 250 (home end) and x = 2768 (far end). Printed belt clamp on the bar, tooth-side pocket up, 2 x M3.
- The belt runs from the left clamp through the idler/pulley S-bend to the right clamp; belt level z = 36 (the clamp hangs under the bar).
- Cut the belt to length LAST, leaving 100 mm of tail at each clamp.

### 5.4: Belt route and wrap

![5.4](../hardware/simul_rail/manual/pages/5_4.png)

### 5.5: Tension the belt

![5.5](../hardware/simul_rail/manual/pages/5_5.png)

## Bag 6: hard stops and cables

### 6.1: Hard stops (homing stops here)

![6.1](../hardware/simul_rail/manual/pages/step_6_1.png)

**Rubber bumper posts in the top slot of both beams, one pair at each end.**

Parts: 4 x bumper post (M5x30 + rubber); 4 x M5 T-nut.

- M5x30 bolt in a T-nut in the beam's TOP slot, rubber bumper on the shank at plate-edge height (z 56 to 62). Post at x = 226 (home) and 2822 (far end), both beams.
- The homing runs the plate into the home posts at low torque and low speed (page 7.2): they must take 30 N without moving; use thread-lock.
- No electronic limit switches in this variant.

### 6.2: Chain in the gap, R28

![6.2](../hardware/simul_rail/manual/pages/step_6_2.png)

**Ground run under the plate, moving run ahead of it.**

Parts: 1 x mini chain 10 x 15, R28, 2.4 m; 2 x M5 inserts; 2 x M5x10 bolt.

- igus energy chain 09.10.028.0 (inner 10 x 15, R28; or E2.15.10.028.0), lying FLAT on the deck BETWEEN the beams at y = -20: fixed end plate + 2 inserts at x = 490 and 510, ground run forward under the plate (chain top z = 22 assumed from hi 15 + walls; the pulley and hub are at z 32 and up: 10 mm margin; the wheel nuts, z 22 and up, are at |y| 33.5 and more, 2.5 mm beside the chain), the bend ahead of the plate, the moving run back to the plate's FRONT edge at z = 56 to 78.
- Heights: under the plate 0 to 32 mm free over the chain (budget: chain 29 mm or less for a 3 mm margin); ahead of the plate the stack is 78 mm tall (centre-line R28; about 94 mm if R28 is the inner radius). The brackets' feet end 35 mm from the line, the chain edge at 31: no ramps needed.
- Chain 2.4 m. Cycle life: about 5 x 10^4 carriage moves in 1000 games: drag-chain-rated cables only (page 6.2a). The boards' near edge stays at 75 mm.

### 6.3: Chain on the carriage

![6.3](../hardware/simul_rail/manual/pages/step_6_3.png)

**Moving end on the bracket at the plate's front edge, cables in, 20 mm slack.**

Parts: 1 x mini chain 10 x 15, R28; 1 x zip ties, spiral wrap.

- Carry in the chain: the servo bus extension, the wrist-camera USB cable and the separate 12 V pair for the carriage servo (page 6.5): ALL DRAG-CHAIN-RATED, outer diameter 3.7 mm or less, dynamic radius 7.5 x OD or less (page 6.2a). The arm's own bus cable stays on the arm.
- Strain relief with zip ties at both ends. The moving run ends at the plate's front edge at plate-underside height (56 mm); ahead of the plate the chain stands 78 mm tall over the gap: check that the arm never sweeps there (not checked in the sim).
- Move the plate by hand to both ends: the bend must not catch the belt clamps, the anchor bars or the stop posts.

### 6.4: Wiring on the arm's servo bus

![6.4](../hardware/simul_rail/manual/pages/6_4.png)

### 6.5: 12 V supply headroom

![6.5](../hardware/simul_rail/manual/pages/6_5.png)

### 6.5b: SAFETY, isolate servo 7's V+

A stock 3-way bus splitter passes V+ straight through and would tie the arm's 12 V to the rail servo's own 12 V. Servo 7's branch must carry signal + GND only: build it without the V+ pin, or pull that pin, or use a power-injection board with the V+ jumper cut. **Meter check BEFORE either supply is plugged in:** servo 7's bus V+ must have NO continuity to the arm's V+ (and GND must be common). Wire colours are not trusted: identify the pins with the meter.

![6.5b](../hardware/simul_rail/manual/pages/6_5b.png)

## Bag 7: power-on, homing, tests

### 7.1: Servo ID and first move

![7_1](../hardware/simul_rail/manual/pages/7_1.png)

### 7.2: Homing against the hard stop

![7_2](../hardware/simul_rail/manual/pages/7_2.png)

### 7.3: Slide-and-return and twist tests

![7_3](../hardware/simul_rail/manual/pages/7_3.png)

### stop: Hazards

![stop](../hardware/simul_rail/manual/pages/stop.png)

## Appendix B: option B (MGN15H rails), kept as the fallback

![B](../hardware/simul_rail/manual/pages/B_1.png)

![B parts](../hardware/simul_rail/manual/pages/B_2.png)

## Open items

- **Wheel stiffness k and creep** (#229): the bench test (pages 0.7, 0.7b: three loads, 24 h hold) decides A or the MGN15H fallback.
- **Cable route** (R28 chain flat in the gap, no station change): a real listing and outer height (29 mm or less) of a 10 x 15 R28 chain, centre-line or inner radius, drag-rated cables of 3.7 mm OD or less (the USB camera cable is the open one), flex test 10^5 cycles, the arm's sweep over the chain ahead of the plate.
- **Station positions** (#345, #315): beam lines and the 75 mm plate clearance are fixed; where the boards sit is not.
- **Arm base on the carriage plate** (#61, T11): the 4 M5 holes come from the repo's plate file; the hold-down is PROVISIONAL.
- **Servo mount and pulley hub**: hole patterns are PLACEHOLDERS (measure the servo and horn); the printed stub is the weakest part; no structural check has been run (ask the structural agent).
- **12 V:** decided on paper (own 12 V 3 A supply for the rail servo); the assumed currents need a bench measurement (#400). CarriageConfig.stroke_mm = 2290 for this beam.
- **Reach with A's plate:** the plate top is 62 mm as in B and the chain is under the plate (nothing above it); a sim reach/clearance check for A has not been run.
- **Insert sizes**: the kit listing was not opened; test pilot holes on scrap.
- **Belt route, anchors, servo position** are my proposal and untested.
- **Beam joints** (4 butt joints with outer plates, inner faces flush to 0.05 mm): the wheels cross them 18 times per move; untested.
