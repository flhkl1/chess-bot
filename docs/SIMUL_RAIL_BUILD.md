# Simul rail on a 2x4 deck: build manual (DRAFT)

> **DRAFT, not final, not verified on hardware.** DRAFT: not final, not verified on hardware. Open items: far-corner station positions (#345, #315), wheel bench test (#229), arm base hold-down on the carriage (#61), and the spring fix.

A LEGO-style manual: every page is a picture first, with the parts of the step and a short caption. The PNG pages are in `hardware/simul_rail/manual/pages/` (index: `manifest.json`, one PDF). This file repeats the same text so it can be searched and printed. Options and prices are in [`SIMUL_RAIL_BUILD_OPTIONS.md`](SIMUL_RAIL_BUILD_OPTIONS.md); the design reasons are in [`SIMUL_RAIL.md`](SIMUL_RAIL.md) (3f, 3g, 3h, 4, 5).

![overview](../hardware/simul_rail/manual/pages/cover.png)

## Which carriage is this manual for

- **Decided 2026-11-23 (user): lean B-wood**, V-wheels on 2040 V-slot beams and an STS3215 servo as the drive, **conditional on the wheel bench test (#229), which has never been run** (it needs the user). `SIMUL_RAIL.md` sections 3f and 4.1 recommend MGN15H rails, and every printed part in `hardware/simul_rail/stl` is for the MGN15H + NEMA17 build.
- **This draft builds option B (MGN15H rails + NEMA17 + GT2 + SKR Mini E3)** for bags 2 to 7, because the repo's parts and the layout file `layout_Bwood.json` are for it, and option A's wheels have no test result. Bags 0 and 1, the inserts, the cable lane and the safety page are common to both. Option A is described in `SIMUL_RAIL_BUILD_OPTIONS.md` and will get its own bags 2 to 5 if the user chooses it.

## What is fixed and what is not

**Does not depend on the station positions:** deck lumber, cutting, flattening (bag 1); marking, drilling, inserts (bag 1); beam and brackets, straightness (bag 2); rails, parallelism, joints (bag 3); carriage plate (blocks pattern), blocks (bag 4); motor, belt, endstops (bag 5); controller, wiring, first power-on, homing, repeatability test (bags 6, 7).

**Depends on them (open: #345, #315, #61):** where the BOARDS sit relative to the beam: station positions are NOT final (#345, #315); the manual only fixes the beam line and the 80 to 100 mm pan-axis distance; the chain lane on the +y side needs boards whose near edge is at least 75 mm from the beam centre line (the pan axis is 100 mm from the playing area: OK; at 80 mm the lane would not fit); how the arm base is held to the carriage plate (#61, T11): the 4 M5 base holes are drawn from the repo's plate file; the hold-down is PROVISIONAL; the carriage plate hole pattern if the station work changes the plate; drill the base holes LAST.

## Constraint: everything on top

Nothing is routed through the deck and nothing is done under it. The B-wood layout's underslung cable chain through a 12 mm slot is replaced by a flat chain on a tray beside the beam (bag 6, `6_2a`): it needs a 35 mm strip, so the boards' near edge must be at least 75 mm from the beam line, which is true for a pan axis 100 mm from the playing area and a 25 mm border (not for 80 mm). The chain top is 71 mm high: 9 mm under the arm's shoulder-bracket sweep; **not checked against the arm in the sim**.

## Bag 0: parts, tools, inserts

### Buy (estimates, nothing ordered)

| item | qty | spec | source / note |
|---|---|---|---|
| MGN15H linear guide kit, 1500 mm rail + 1 MGN15H block | 4 | unbranded ZF-class kits are what section 12 row 1 lists; 15 mm rail, MGN15H block 32 x 58.8 x 16 mm, M3 mounting pattern 25 x 25 mm | SIMUL_RAIL.md s12 row 1 (B09KRJP69G); 4 kits = 4 rails + 4 blocks; two rails are cut to 960 mm |
| 4080 T-slot aluminium, 8 mm slot, ONE closed face, 1500 mm | 2 | 80 x 40 mm profile; closed face goes on the underside so both top slots stay open; section data (Ix) not in the listing: ask or measure | s12 row 2 (B0CSG9CHKF); each cut to 1310 mm |
| M8 slot T-nuts + M8 button / socket bolts, hardware kit for 4040/4080 | 1 kit (120 pcs) | need: 12 + 8 = 20 T-nuts M8 (brackets + joint plates), 20 bolts M8x16 | s12 row 4 (B0FPFKV5M4) |
| M3 slot T-nuts for an 8 mm slot | 100 | rail screws, one per 60 mm hole: 82, plus spares | not sourced; check they fit an 8 mm slot |
| M3x10 socket / button head screws, stainless | 120 | 82 rail screws + 16 block screws + spares; MGN15 rail holes take M3 with a 6 mm counterbore | any M3 assortment |
| 40 x 40 mm L-brackets for 40-series profile (3-4 mm steel or cast), 8.5 mm holes | 12 | one T-nut M8 on the beam side and one M8 bolt into the insert on the deck side | NOT sourced (hardware or online); thickness 3 mm minimum |
| Straight joining plate for 40-series (side face), 4 holes | 2 | joint of the two beam halves at x = 1524 mm | NOT sourced |
| 6061 aluminium plate, 1/4 in (6.35 mm), 12 x 12 in | 1 | cut to 300 x 110 mm: the carriage plate (fits the 305 x 305 plate with 5 mm to spare in one direction) | s12 row 7 (B08Z8DYVWL) |
| NEMA17 stepper 17HS19-2004S1, 59 N.cm, 2 A, 48 mm | 1 (pack of 3) | seller specs | s12 row 8 (B0B76CKYW2) |
| Controller BIGTREETECH SKR Mini E3 V3.0 (TMC2209 UART) | 1 | check it is the V3.0 revision; flashes by SD card | s12 row 9 (B0DFH6HDJ4); not in the repo before this manual: proposed here |
| GT2 20T drive pulley, 5 mm bore, for 6 mm belt | 1 pack | grub screw on the shaft flat | s12 row 10 (B0G49YW1V3) |
| GT2 20T idler pulleys with bearing, 5 mm bore, for 6 mm belt | 1 pack | 2 used, with M5 shafts | s12 row 11 (B07J4JC2N7) |
| GT2 6 mm belt, 5 m kit | 1 (2nd is a spare) | needed about 2.8 m (beam 2.62 m + path on the carriage); the belt cannot be joined | s12 row 12 (B0GWSJQR6L) |
| KW12-3 roller micro switches (SPDT) | 1 pack (10) | 2 used, wired normally-closed | s12 row 13 (B07X142VGC) |
| Drag chain 15 x 30 mm, openable, 1 m | 2 | about 1.5 m used; check 'openable' | s12 row 14 (B07M7WNHPF) |
| 24 V 10 A power supply (stepper + controller) | 1 | needs a fused mains inlet and a cover; the arm keeps its own 12 V supply | s12 row 15 (B078RYWZMH) |
| Aluminium flat bar 40 x 3 mm, 1.5 m (chain tray) | 1 | hardware store | not sourced |
| Aluminium angle 25 x 25 x 3 mm (belt posts), 0.3 m | 1 | 2 posts of 60 mm | not sourced |
| M5x30 bolts + nylon-lock nuts + washers (idler shafts) | 2 + extras | M5 assortment | any |
| M4x16 bolts + nylon-lock nuts + washers (motor mount slots, idler brackets) | 10 | M4 assortment | any |
| Deck screws #8 x 2-1/2 in, countersunk | 250 | planks to cross rails: 14 x 8 x 2 = 224, plus spares | hardware store |
| 22 AWG stranded wire, 4-core (motor) + 2-core x 2 (switches); JST/Dupont crimp connectors | 3 m each | crimp tool needed | hardware / online |
| 5 A fuse + holder, mains switch, spiral cable wrap, zip ties, adhesive cable clips | 1 set |  | any |
| Rubber bump stops (10 mm), 2 | 2 | beyond the end switches | any |
| Plastic or brass shims 0.5 mm and 0.1 mm | 1 pack | under brackets (flatness) | any |

### Make

| item | qty | spec | how |
|---|---|---|---|
| 2x4 lumber, 10 ft (actual 38 x 89 x 3048 mm), straight, kiln-dried | 18 | 14 planks laid flat across the width + 4 boards for 8 cross rails (2 rails of 1246 mm from each) | cut list below |
| Cross rails, 2x4 on edge, 1246 mm | 8 | under the planks, pitch about 419 mm (first at x = 59 mm, last at x = 2989 mm) | saw |
| Beam halves, 4080, 1310 mm | 2 | from the two 1500 mm bars (190 mm left over each); joint at the deck centre (x = 1524 mm) | hacksaw or cut-to-length service, deburr |
| MGN15 rail pieces | 4 | line A: 1500 + 960 mm, line B: 960 + 1500 mm (joints at x = 1794 and 1254 mm; 270 mm from the beam joint, 540 mm from each other); the 960 pieces are cut from two kits | hacksaw / abrasive cut-off, deburr, file the end square |
| Carriage plate 300 x 110 x 6 mm, 6061 | 1 | drilling: 16 x M3 clearance (3.4 mm) on four 25 x 25 mm patterns, 4 x M5 (5.5 mm) for the arm base, the motor and idler holes drilled through the printed parts; see page 4.1 | saw, drill, deburr (no CNC) |
| Chain tray, flat bar 40 x 3 mm, 1250 mm | 1 | screwed to 6 M5 inserts in the deck, +y side | saw, drill |
| Belt posts, angle 25 x 25 x 3 mm, 60 mm | 2 | bolted into the beam's side slot at both ends | saw, drill |
| Printed (PLA, X1C or MK3S+, all well under 120 mm): motor_mount x1, belt_clamp x2, idler_bracket x2, endstop_flag x2 | 7 | hardware/simul_rail/stl/*.stl (parts_check.json: watertight, fit both beds) | printer |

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
| Aluminium or steel straightedge, 1.5 to 2 m (or a 2 m level) | deck flatness and beam straightness |
| Feeler gauges 0.02 to 1 mm | gaps at joints and under brackets |
| Dial indicator 0.01 mm with magnetic base | rail parallelism and repeatability test |
| 1 m level (and a phone level app) | beam level |
| Cordless drill / driver + brad-point bits 3, 4.5, 8.5, 11 mm + countersink | pilot holes, plate holes |
| Depth stop collar (or masking tape flag) | insert holes |
| Hex key set 2, 2.5, 3, 4, 5, 6 mm (and 8 mm) | M3 to M8 screws and the hex sockets of the inserts |
| 6+ clamps (F or C) | holding rails, straightedge, plate |
| Hand saw or circular saw (2x4), hacksaw or mitre saw with a non-ferrous blade (aluminium) | cut lumber, beam, rails |
| Files, deburring tool, 400-grit on a flat block | deburr cut ends, dress joints |
| Hand plane or random-orbit sander | flatten deck high spots |
| Small screwdrivers, side cutters, wire strippers, crimper | electronics |
| Multimeter | continuity, supply check, switch check |
| Soldering iron (optional) | only if you join wires |
| 3D printer (X1C or MK3S+), PLA | 7 small parts |
| Computer + SD card + USB cable | flash Marlin, send G-code |
| Phone app 'guitar tuner' or a spring scale (optional) | belt tension check |

### Inserts (ATHYUTH 121-piece kit)

ASSUMPTION (please confirm): the ATHYUTH 121-piece kit of zinc-plated steel, hex-socket, flanged screw-in threaded inserts for wood (M4x10 x30, M5x10 x30, M6x10 x20, M6x15 x15, M8x15 x10, M8x20 x10, M10x25 x6). The listing and its drawings were not opened here, so the pilot-hole sizes below are typical values for this kind of insert in softwood. TEST EVERY SIZE ON A SCRAP OF THE SAME 2x4 FIRST.

| insert | in kit | outer thread dia (typical, mm) | pilot hole (typical, softwood, mm) | hex key (mm, measure) | used for |
|---|---|---|---|---|---|
| M4x10 | 30 | 7.0 | 6.0 | 3 | controller box feet (4); spares |
| M5x10 | 30 | 8.0 | 7.0 | 4 | chain tray (6); PSU bracket (4); spares |
| M6x10 | 20 | 10.0 | 8.5 | 5 | not used (spares) |
| M6x15 | 15 | 10.0 | 8.5 | 5 | not used (spares) |
| M8x15 | 10 | 12.5 | 11.0 | 6 | 2 of the 12 bracket inserts (the ones nearest the deck ends); 8 spare |
| M8x20 | 10 | 12.5 | 11.0 | 6 | 10 of the 12 bracket inserts (all of them used) |
| M10x25 | 6 | 15.0 | 13.5 | 8 | not used (spares) |

- Pilot hole depth = insert length + 2 mm; tape a flag on the bit as a depth stop. Drill square (guide block or drill stand).
- Edge distance in the 38 x 89 mm plank face: keep every insert centre at least 2 x its outer diameter from a plank edge (M8: 25 mm) and at least 40 mm from a plank end. The bracket marks are 57 mm from the beam axis, which is 12.5 mm off the middle of the 89 mm plank and 32 mm from the nearest plank edge: OK.
- M8x20 is 20 mm long in a 38 mm plank: 18 mm of wood stays under it. Do not use the M10 or the long inserts on the planks (plank is only 38 mm).
- Screw in with the hex key until the flange sits flat on the surface; stop when it seats (do not crush the flange into the fibre). If it spins without biting (hole too big), glue it with epoxy or move to the next size down.
- Pull-out in pine is not published for these inserts; the design needs far less than the assumed capacity (about 60 N per bracket, 12 brackets, SF about 15 on an assumed 1 kN), see section 'Loads'. Test one insert by hanging 20 kg from a bolt before relying on them.

Loads (from docs/SIMUL_RAIL.md 3f and 4.4): fault envelope 37.4 N.m about the rail axis; roll couple about 288 N per side over a 130 mm stance; with 6 brackets per side that is about 50 N per bracket. Deck mass about 85 kg (14 planks 69 kg + 8 cross rails 16 kg, pine at 480 kg/m3: estimate): sliding SF and tip SF are far above 2 for a deck this heavy; still, it needs to rest on supports under every cross rail end and in the middle (trestles or legs).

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

- Check every 400 mm along the beam line and across the 80 mm band under the beam.
- The beam carries the straightness; the deck only has to be flat to about 0.5 mm under the brackets (shims, page 2.3).
- Wood moves with humidity: look again after a week.

### 1.4: Mark the beam line

![1.4](../hardware/simul_rail/manual/pages/step_1_4.png)

**Chalk the centre line, then mark 12 bracket spots.**

Parts: 1 x tape measure; 1 x combination square; 1 x chalk line, pencil.

- Centre line = the seam between planks 7 and 8. Bracket marks at x = 350, 830, 1300, 1750, 2230, 2710 mm from the left end, 57 mm either side of the line.
- Every mark at least 32 mm from a plank edge and 40 mm from a plank end.
- Keep x = 1464 to 1584 mm free for the joint plates.

### 1.5: Drill the pilot holes

![1.5](../hardware/simul_rail/manual/pages/step_1_5.png)

**Drill each mark square to the deck: 11 mm, 22 mm deep (test on scrap).**

Parts: 1 x drill + 11 mm brad-point bit; 1 x depth flag.

- Pilot hole 11 mm for the M8 inserts (typical for this kind of insert: test a scrap of the same 2x4 first), depth = insert length + 2 mm.
- Tape a flag on the bit as a depth stop; drill square (guide block).
- 10 holes for M8x20 and 2 holes (x = 350 mm) for M8x15: shorter depth 17 mm.

### 1.6: Screw in the inserts

![1.6](../hardware/simul_rail/manual/pages/step_1_6.png)

**Hex key turns each insert in until its flange sits flat.**

Parts: 12 x M8 insert x20 / x15; 1 x hex key.

- Hex key (M8 insert: about 6 mm, check the socket); stop when the flange touches, do not crush it.
- Hole too loose and the insert spins? Epoxy it or take the next size down.
- Proof test one: M8 bolt in, hang 20 kg: it must not move.

## Bag 2: beam

### 2.1: Brackets on the beam

![2.1](../hardware/simul_rail/manual/pages/step_2_1.png)

**T-nut, bracket, M8x16: finger-tight, 12 brackets.**

Parts: 2 x 4080 beam half, 1310 mm; 12 x 40 x 40 L-bracket; 12 x M8 T-nut; 12 x M8x16 bolt.

- Slide an M8 T-nut into the side slot from the end; the bracket's upright leg lies against the beam face.
- 6 brackets per side at x = 350, 830, 1300, 1750, 2230, 2710 mm: beam half A takes the first three, half B the rest.
- Leave all bolts finger-tight.

### 2.2: Join the two halves

![2.2](../hardware/simul_rail/manual/pages/step_2_2.png)

**Two plates in the side slots; top faces flush to 0.05 mm.**

Parts: 2 x straight joining plate; 8 x M8 T-nut; 8 x M8x16 bolt; 1 x straightedge.

- File both end faces square. Press both top faces against a straightedge while you tighten the plates.
- Check with a feeler: step 0.05 mm or less, gap 0.1 mm or less.
- Joint plates: 4 x M8x16 + T-nut each, one on each side face.

### 2.3: Bolt down, shim, straighten

![2.3](../hardware/simul_rail/manual/pages/step_2_3.png)

**Beam on the brackets, M8x20 into every insert, shims where the feeler goes.**

Parts: 12 x M8x20 bolt + washer; 1 x shims 0.5 and 0.1 mm; 1 x straightedge; 1 x level.

- Beam on the brackets, M8x20 + washer into each insert, finger-tight. Shim a bracket foot with 0.5 mm plastic where a 0.1 mm feeler goes under.
- Straightedge on the beam top: 0.2 mm or less over any 1 m. Level across the top within 0.1 mm.
- Tighten from the middle outward in 3 passes and re-check after each.

## Bag 3: MGN15H rails

### 3.1: Rail A, the datum

![3.1](../hardware/simul_rail/manual/pages/step_3_1.png)

**Rail A first: finger-tight, against a straightedge, then middle outward.**

Parts: 4 x MGN15 rail, 1500 / 960 mm; 82 x M3x10 + M3 T-nut; 1 x straightedge.

- Slide M3 T-nuts into the top slot (one per rail hole, 60 mm pitch) from the beam end before the rail goes on.
- Press the rail's reference edge against a clamped straightedge, finger-tight, then tighten from the middle outward in 2 passes.
- Rail A (y = -20 mm) is the datum; rail B follows.

### 3.2: Rail B parallel to rail A

![3.2](../hardware/simul_rail/manual/pages/step_3_2.png)

**Indicator on a block on rail A, tip on rail B: 0.05 mm over the length.**

Parts: 1 x dial indicator + magnetic base; 1 x MGN15H block.

- Slide the block the whole length: the reading varies 0.05 mm or less (accept 0.1 mm). If not, loosen rail B, tap it across, tighten from the middle.
- Then roll the block along rail B: no tight spot anywhere.
- Rails: line A = 1500 + 960 mm, line B = 960 + 1500 mm.

### 3.3: Rail joints

![3.3](../hardware/simul_rail/manual/pages/step_3_3.png)

**Straightedge and feeler across each joint: step 0.05 mm or less.**

Parts: 1 x feeler gauges; 1 x file + deburring tool.

- Cut ends square and deburr. Butt the pieces with a gap of 0.1 mm or less.
- Joints at x = 1254 mm (line B) and x = 1794 mm (line A); the beam joint is at x = 1524 mm: each rail joint sits over one continuous beam piece.
- A block must cross every joint without a click.

## Bag 4: carriage

### 4.2: Blocks and plate on the rails

![4.2](../hardware/simul_rail/manual/pages/step_4_2.png)

**Plate on four blocks, screws finger-tight, slide, then tighten.**

Parts: 4 x MGN15H block; 1 x plate 300 x 110 x 6; 16 x M3x10 screw.

- Blocks go on from the end of the rail; never slide a block off a rail without a dummy rail (the balls fall out).
- Plate on the blocks, M3x10 finger-tight; run the carriage the whole length and tighten while it rolls free: no stiff spot.
- Drill the arm-base holes in the plate LAST (page 4.3).

## Bag 5: drive

### 5.1: Motor and drive pulley

![5.1](../hardware/simul_rail/manual/pages/step_5_1.png)

**Printed mount on the plate edge, motor on top, pulley on the shaft.**

Parts: 1 x NEMA17 17HS19-2004S1; 1 x motor mount (printed); 1 x GT2 20T pulley.

- Print motor_mount; use it as the template for 2 x M4 holes in the plate edge (slots left loose for tension).
- Motor on the mount with 4 x M3x10; its shaft goes down through the plate edge.
- Drive pulley (20T): grub screw on the shaft flat, belt level 49 to 55 mm above the table.

### 5.2: Two idlers

![5.2](../hardware/simul_rail/manual/pages/step_5_2.png)

**Idler brackets under the plate edge, one on each side of the drive pulley.**

Parts: 2 x idler bracket + pulley; 2 x M5x30 + nut.

- Printed idler bracket under the plate edge: 2 x M4 with nylon-lock nuts (drill through the part); idler pulley on an M5x30 bolt.
- Idler A and B on either side of the drive pulley give the belt an S-bend: at least 6 belt teeth must wrap the drive pulley.
- Print 2 brackets; there is a spare in the BOM.

### 5.3: Belt posts and clamps

![5.3](../hardware/simul_rail/manual/pages/step_5_3.png)

**A post in the side slot at each beam end, a clamp on the post.**

Parts: 2 x angle post 60 mm; 2 x belt clamp (printed).

- Post (angle 25 x 25, 60 mm) in the beam's side slot: 2 x M5 + T-nut, 8 mm in from the end.
- Printed belt clamp on the post: belt teeth in the pocket, 2 x M3.
- Same at the right end (x = 2834 mm).

### 5.4: Belt route

![5.4](../hardware/simul_rail/manual/pages/step_5_4.png)

**Left clamp, idler A, drive pulley, idler B, right clamp.**

Parts: 1 x GT2 belt 6 mm, 2.8 m.

- Schematic: the belt is drawn straight; it bends round the idlers and the drive pulley.
- At least 6 teeth on the drive pulley: count them.
- Leave 100 mm of belt spare at the clamps: tension and cut last (page 5.5).

## Bag 6: limits and cables

### 6.1: End switches and flags

![6.1](../hardware/simul_rail/manual/pages/step_6_1.png)

**A switch at each end in the side slot, a flag tab on the plate.**

Parts: 2 x KW12-3 switch; 2 x endstop seat (printed) + flag tab; 2 x rubber bump stop.

- KW12-3 in its printed seat, seat in the side slot (M5 T-nut), roller toward the carriage, wired normally-closed.
- Aluminium tab as the flag on the plate edge: the roller trips about 5 mm before the bump stop; soft limits in Marlin 20 mm inside.
- Rubber bump stop 10 mm beyond the switch.

### 6.2: Chain tray on top

![6.2](../hardware/simul_rail/manual/pages/step_6_2.png)

**A flat bar on 6 inserts beside the beam, the chain lies flat on it.**

Parts: 1 x flat bar tray 1250 mm; 2 x drag chain 15 x 30 mm; 6 x M5 inserts.

- Tray: flat bar 40 x 3 mm on 6 M5 inserts at y = 44 to 74 mm (+y side). The chain lies flat on it, bend radius R28.
- Fixed end at the deck centre (x = 1524 mm); moving end bracket on the plate side with M4.
- The lane needs the boards' near edge at least 75 mm from the beam line (100 mm pan-axis distance: OK; 80 mm: no).

### 6.3: Chain on the carriage

![6.3](../hardware/simul_rail/manual/pages/step_6_3.png)

**Moving end on the plate side, cables in the chain, 20 mm slack at both ends.**

Parts: 2 x drag chain 15 x 30 mm; 1 x zip ties, spiral wrap.

- Carry in the chain: motor cable, switch cables, the arm's 12 V and USB cable, the wrist-camera cable (an optical USB cable's bend radius in a chain is untested).
- Strain relief with zip ties at both ends.
- Move the plate by hand to both ends: nothing may snag; keep the chain out of the arm's sweep.

### 4.1: Make the carriage plate

![4_1](../hardware/simul_rail/manual/pages/4_1.png)

### 5.5: Tension and count the steps

![5_5](../hardware/simul_rail/manual/pages/5_5.png)

### 6.2a: Why the lane needs 100 mm

![6_2a](../hardware/simul_rail/manual/pages/6_2a.png)

### 6.4: Wiring (proposal)

![6_4](../hardware/simul_rail/manual/pages/6_4.png)

### 7.1: Power on with no arm

![7_1](../hardware/simul_rail/manual/pages/7_1.png)

### 7.2: Marlin settings (proposal)

![7_2](../hardware/simul_rail/manual/pages/7_2.png)

### 7.3: Slide-and-return and twist tests

![7_3](../hardware/simul_rail/manual/pages/7_3.png)

### stop: Hazards

![stop](../hardware/simul_rail/manual/pages/stop.png)

## Open items

- **Wheels or rails (A or B)**: user decision pending; the wheel bench test is #229.
- **Station positions** (#345, #315): where the boards sit; the beam line and the 80 to 100 mm distance are fixed, nothing else.
- **Arm base on the carriage plate** (#61, T11): the 4 M5 holes come from the repo's plate file; the hold-down is PROVISIONAL.
- **Controller**: the SKR Mini E3 + Marlin proposal has no driver in the repo.
- **Cable chain lane** versus the arm's sweep: not checked in the sim.
- **Insert sizes**: the kit listing was not opened; test pilot holes on scrap.
- **Belt path and anchors** (side belt, posts, S-bend round two idlers) are my proposal and untested; the repo's plate STL assumes a belt through slots at y = 0.
