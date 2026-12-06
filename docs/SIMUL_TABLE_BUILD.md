# The table and the rail (4 x 8 ft). Build plan, DRAFT

DRAFT, not built. Design only: **no prices and no estimates of prices anywhere** (user rule); a separate agent reads the real Home Depot listings. Numbers are estimates from `hardware/simul_rail/manual/table_model.py` unless marked. Parts: `docs/simul_table_parts.yaml` (machine readable, 19 Home Depot lines, 4 online lines, 9 studs).

## 1. Verdict: E (the table is the rail) against D (tubes on the table)

| | **D: EMT tubes on saddles on a plain 4 x 8 top** (decided) | **E: angles in the top, the table is the rail** (not chosen) |
|---|---|---|
| Roll stiffness about the beam (estimate) | about 2,600 N.m/rad (trucks 3,590 in series with the plank) | about 5,000 (3-point support) to 12,000 (4-point, rigid across) |
| Platform top | 62 mm | 62 mm (30 mm bearing stack + 18 + 12 mm plank layers + shim) |
| Boards' near edge | 75 mm | 75 mm |
| Clearances | 2 mm plank over the tube, 2 mm truck over the sheet | foot 0.3 mm inside the deck's underside, 1.5 mm each side in the 84 mm lower gap |
| Cutting | 2 conduit cuts (tubing cutter), nothing in steel | **10 m of steel angle and flat bar to cut and drill (hacksaw needed), 2-layer top with a 50 mm gap in the skin and an 84 mm gap in the deck, hold-down straps screwed under the skin** |
| Tolerance to warped 2x4s | tubes bridge 383 mm between saddles; the 2 mm clearances need straight stringers | the track IS the table: a 4-point support binds on any twist, so it needs a 3-point rocker; gaps must hold +-1 mm |
| Build difficulty | bolts and glue | table gap precision, steel work, sliding the platform in from the end |

**D stays the main design:** E is about twice as stiff on paper but needs steel cutting the user cannot do without a saw, a two-layer table with tight gaps, and more material; its stiffness advantage is not needed (the sim stayed clean down to 1,210 N.m/rad, #345). E's printed parts (`hardware/simul_rail/stl_e/e_cap.stl`, `e_keel.stl`, checks in `parts_check_e.json`) stay in the repo as the upgrade path; the E design is sketched in section 7. The user's other AI suggested the same core (EMT, 608 bearings pinching each rail above and below, GT2 belt, worm-gear DC motor): D is that, with the STS3215 kept because it is already on the arm's bus and supply and reports position; the 24 V worm-gear motor (Uxcell 95 RPM, self-locking) needs a driver and its own supply: listed in the YAML as an alternative only.

## 2. Does it fit 48 in? (per side, from the rail line, mm; the table half-width is 609.6)

| board | rail line to board edge | board depth | margin at the outer edge |
|---|---|---|---|
| 20 in tournament or roll-up board (57 mm squares, about 1 in borders) | 75 | 508 | **+26.6** (fits) |
| 2 ft board, 3 in borders, as sold | 75 | 610 | **-75.0: does not fit; also far squares at 75 + 76 + 457 = 608 mm from the rail line are out of the arm's reach** |
| 2 ft board with the near border trimmed 76 to 25 mm | 75 | 559 | -24.0 (border overhangs the table edge; still too far for the arm per #345) |

So **48 in is the minimum and fits standard 20 in boards with 26.6 mm to spare per side; 2 ft boards are not playable at any table width.** Length: 8 ft holds a row of 4 boards (rows of 2.16 to 2.27 m in `docs/SIMUL_RAIL.md` section 3f). Rail stroke on a 96 in tube: 96 in - 2 x (end stop 30 + truck half-length 107 mm) = about 2,160 mm, enough for the first to last board centres (about 1,740 mm) plus margin.

## 3. The table

- **Top:** one 4 x 8 ft sheet, **uncut**, 7/16 in OSB or 15/32 in plywood (the shopper takes the lower listed price of the flat ones; reject any cupped sheet). It is screwed to the frame and acts as the diaphragm. Top height 30 in (leg 29-1/2 in).
- **Frame (2x4, 96 in studs, 9 of them):** 2 long aprons on edge (96 in, flush with the sheet's long edges), 2 end rails (45 in) between them at the ends, **2 stringers on edge (93 in) centred under the rails at y = +-41 mm**, 3 cross-rail pairs at x = 24, 48, 72 in (each piece 20-1/8 in, from an apron to the stringer's outer face; none between the stringers), 4 legs (29-1/2 in) inside the corners, 4 knee braces (16 in, square cut) leg to apron. Everything is butt-joined with a bead of wood glue and 2 x #8 x 3 in screws per joint (pre-drill is optional with star-drive deck screws).
- **Why the stringers:** the saddles screw through the sheet into them, and they are straight beams under each rail; a 2x4 on edge over a 610 mm span between cross rails deflects 0.08 mm under the 354 N per stringer of a 29 N.m roll couple (82 mm lever): the two stringers give about 14,000 N.m/rad of table roll stiffness, in series with the rail's 2,600 (so the rail dominates).
- **Stability (estimates, ASSUMED: 2x4x8 4.4 kg, sheet 20 kg, 2-screw butt joint 1,500 N.m/rad, SPF E = 9 GPa):**

| | table M (9 studs, knee braces) | M without braces |
|---|---|---|
| mass | 60 kg | 60 kg |
| tipping about the long leg line (legs 1.18 m apart), arm fault torque 29 N.m treated as external plus a 4 kg arm at 0.6 m reach (23.5 N.m) | safety factor 6.6 | 6.6 |
| normal load 3 N.m | no tipping issue | |
| sway (racking), 50 N push at the top | 0.5 mm, 6.7 Hz | 2.3 mm, 3.0 Hz (a wobbly table: do not skip the knee braces) |
| sag of an apron under the table's own weight | about 2.6 mm at mid (smooth; the tube and the table bow together, so it does not change the clearances) | |

  Tipping and sliding are not the limit: the arm's torques are internal (belt and arm are bolted to the table). If the sway test below shows more than 1 mm, add 2 middle legs (one more stud) and lower stretchers.
- **Racking test after building:** push 50 N sideways at a top corner in both directions with a luggage scale; the corner should move under 1 mm.

## 4. Cut list (Home Depot Emeryville; you need only the drill/driver at home)

Ask at the lumber/panel desk (they cut plywood rips and crosscuts and 2x4 crosscuts; ask what the free-cut limit is and do the cuts in this order). Tolerance +-1/8 in is fine.

| item | cuts |
|---|---|
| 4 x 8 sheet | none |
| 2 x 2 ft 3/4 in sanded plywood panel | 1 piece 17-3/4 x 6 in (450 x 150 mm), keep the rest |
| 2x4x96 stud 1, 2 | none (long aprons) |
| stud 3, 4 | 93 in (take 3 in off): stringers |
| stud 5 | 45 in + 45 in: end rails (6 in scrap) |
| stud 6 | 4 x 20-1/8 in: cross rails |
| stud 7 | 2 x 20-1/8 in (cross rails, total 6) + 1 x 29-1/2 in (leg) |
| stud 8 | 3 x 29-1/2 in (legs, total 4) |
| stud 9 | 4 x 16 in: knee braces |
| conduit | **not a store cut:** cut both 10 ft tubes to 96 in with the tubing cutter (rotate it, tighten a quarter turn per revolution, deburr the end with the cutter's reamer or a file); ask the electrical desk first whether they will cut |

Total 18 stud cuts + 1 plywood cut.

## 5. Parts spec (every item; sizes, material, quantity, purpose in `simul_table_parts.yaml`)

**Home Depot (19 lines):** the sheet; 9 studs; the plywood panel; 2 EMT tubes; the tubing cutter; #8 x 3 in screws (80); #8 x 1-1/2 in screws (130); wood glue; epoxy syringe; 1-1/2 in spade bit; a 4 ft level or straightedge; M8 x 25 bolts (26) and nylon-lock nuts (26); M5 x 40 bolts with washers (8); M3 x 8 grub screws (16); M3 x 10 screws and nuts (4); 2 rubber bumpers; a bungee cord; sandpaper.
**Not at Home Depot (online):** 30 x 608-2RS bearings; the STS3215 (12 V, the arm's listing); GT2 belt 6 mm open ended 3 m; the servo cable 3 m; (alternative only: the 24 V worm-gear motor with driver and supply).
**Owned:** printer and PLA; drill/driver; the M4 to M10 inserts (8 x M5 in the truck flanges; the print hole is 6.8 mm, check the insert's outer diameter).
**Printed:** 4 trucks, 14 saddles, 2 end stops, 1 pulley, 8 shims (`hardware/simul_rail/stl_d/`).
Everything fits a Home Depot rental pickup (8 ft bed): the longest items are the 8 ft sheet and studs and the 10 ft conduit (3 ft overhang past the tailgate: tie a flag, or cut the tubes in the lot with the cutter first).

## 6. Build steps (table, then the rail)

1. Store cuts (section 4). Check each stud for crown and twist: use the two straightest as stringers.
2. **Frame:** on a flat floor lay the 2 aprons on edge 45 in apart, glue and screw the 2 end rails between them (flush with the apron ends), then the 2 stringers between the end rails (centres 41 mm either side of the middle line: mark the middle, stringer faces at 22 mm and 60 mm), then the 6 cross rails (3 each side at x = 24, 48, 72 in from the end).
3. **Legs:** a leg in each corner under the frame, flush to the floor side, 2 screws through the apron and 2 through the end rail; knee brace from each leg to the apron (square-cut, 2 screws each end).
4. **Top:** turn the frame onto its legs on a flat floor, lay the sheet, screw down every 8 in along the aprons, end rails, stringers and cross rails. Straightedge the two rail strips (y = +-41 +-30 mm): flat to 1 mm along each; sand or shim if not.
5. **Mark and fit the saddles:** two lines at y = +-41 mm; 7 saddles per rail at x = 70 + 383 i mm (i = 0..6) on the stringers (2 x #8 x 1-1/2 in each through the sheet into the stringer).
6. **Rail:** cut the tubes to 96 in; slide 2 trucks onto each tube, lower the tube with its trucks onto the saddles, epoxy each saddle contact, let cure; end stops 30 mm from the tube ends. Then follow `SIMUL_RAIL_OPTION_D.md` steps 4 to 12 (preload, plank, arm base, servo, belt, cables, bench test first).
7. **Plank:** drill the 4 tower slots with the spade bit (3 overlapping 1-1/2 in holes per slot, centres 14.5 mm apart along x, ease with sandpaper until a tower slides through).

## 7. E sketch (for the record)

Skin 18.3 mm plywood top with a 50 mm gap, deck 2x4s 84 mm apart under it, 3/4 in steel angle (top leg on the skin, vertical leg down the gap face) as running and guide surface, 1/2 in x 1/8 in flat bar under the skin's overhang as the hold-down surface; a printed cap (rides the angles on 608 bearings in preload slots, guide bearings on vertical M8 axles) and keel (stem through the gap, foot with the hold-down bearings under the skin) at two stations; platform slides in from the table end. The two printed parts exist and check watertight; the preload screw details for the guides are not designed, and the 4-point support needs a rocker on a warped table.

## 8. Open items

1. Real Home Depot listings, stock and sizes (separate agent); the store's cut rules and conduit cutting.
2. Table weight, joint stiffness and sheet flatness are assumptions: the racking test (section 3) is the check.
3. D's own open items (`SIMUL_RAIL_OPTION_D.md`): untested truck, 2 mm clearances, roll stiffness 2,600 estimated, servo horn pattern (#400).
4. The 383 mm saddle pitch (tube span) is one stringer-screw per 2x4 face; check the screws do not split the stringer's edge (pre-drill 3 mm).
