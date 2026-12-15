> **DRAFT, geometry NOT FROZEN (#593): do not buy or cut lumber, OSB or tubes from this document.** Prices and cut lists here were read on 2026-12-05 and the table dimensions may still change.
>
> **Superseded for the build by docs/SIMUL_BUILD_GUIDE.md (#591, tracked in #593); this doc is history.** The header claim "no shoulder change" in section 7 is not verified: executed reach at the real -7 deg shoulder floor is still running (#345, #593).

# The table and the rail (4 x 8 ft). Build plan, DRAFT

DRAFT, not built. Design only: **no prices and no estimates of prices anywhere** (user rule); a separate agent reads the real Home Depot listings. Numbers are estimates from `hardware/simul_rail/manual/table_model.py` unless marked. Parts: `docs/simul_table_parts.yaml` (machine readable). Drawing: `docs/simul_table_merged.png`.

## 1. Verdict: E (the table is the rail) against D (tubes on the table)

| | **D: EMT tubes on saddles on a plain 4 x 8 top** (decided) | **E: angles in the top, the table is the rail** (not chosen) |
|---|---|---|
| Roll stiffness about the beam (estimate) | about 2,600 N.m/rad on a rigid table, about 2,000 on the nailed OSB table with stringers | about 5,000 (3-point support) to 12,000 (4-point, rigid across) |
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

So **48 in is the minimum and fits standard 20 in boards with 26.6 mm to spare per side; 2 ft boards are not playable at any table width.** Length: 8 ft holds a row of 4 boards (rows of 2.16 to 2.27 m in `docs/SIMUL_RAIL.md` section 3f). Rail stroke on a 92 in tube: 92 in - 2 x (end stop 30 + truck half-length 107 mm) = about 2,070 mm, enough for the first to last board centres (about 1,740 mm) plus margin.

## 3. The table: the user's 4 x 8 plan (nailed, hammer only) merged with the rail

Base: the other assistant's plan (`4x8 Table Build Plan (under $50).pdf`: 7/16 OSB, 92-1/4 in #2 fir 2x4s, 10d nails; frame 92-1/4 x 47-3/4 in; top 29-15/16 in). Prices below are theirs and the shopper's real Emeryville listings (read 12-05, `shopper/shopping_list.md`), not mine. **What the rail changes (and nothing else):**

1. **No transport cuts.** The user hires the 10 ft flatbed, so the sheet stays one piece and the two rails stay whole 92-1/4 in boards (their plan cut both in halves for a car). The sheet is also about 1.8 times as stiff whole (their own number).
2. **Two stringer lines under the tubes (+2 boards).** Each line is 3 pieces of 2x4 on edge between the 4 joists, centred under a tube (y = +-41 mm from the table centre line): 28, 30-1/4 and 28 in. Without them the saddles sit on bare OSB, which sags about 0.011 mm/N under a 13 x 40 mm foot (their own plate figure; the plate formula gives 0.016): the platform's roll stiffness would be only **about 500 N.m/rad (360 by the plate formula)**, under the sim's clean 1,210.
3. **No middle legs.** They are there for their rail joint and a 200 lb person on the edge; with whole rails and nobody sitting on it, 4 corner legs do. The 4 knee braces come from the legs' spare board (see the cut list).
4. **Tubes** cut to 92 in (one cut each, tubing cutter), flush with the frame ends; **saddles** at x = 70, 420, 768, 1170, 1575, 1950, 2272 mm along each tube (two sit on the middle joists at 768 and 1575; the other five land on a stringer piece; every screw hole is on wood: checked against the piece ends).

**Numbers (`table_model.py`, ASSUMED: nail slip 1 N/um, 2 nails per face, OSB 20 kg, 2x4 4.2 kg):**

| | sway along the length, 50 N | sway across, 50 N | mass |
|---|---|---|---|
| their plan: 6 legs, no braces | 5.9 mm (2.2 Hz) | 5.9 mm | 45 kg |
| merge, 4 legs, no braces | 8.8 mm (1.6 Hz) | 8.8 mm | 54 kg |
| **merge + 4 knee braces to the end joists (8 boards)** | 8.8 mm | **0.5 mm (7.0 Hz)** | 54 kg |
| merge + 8 braces, both directions (9 boards) | **0.1 mm (15.7 Hz)** | 0.5 mm (6.8 Hz) | 58 kg |

The OSB top does not stop the legs racking (it only keeps the top square), so a nailed frame without braces sways several mm per 50 N; their advice "push a long side against a wall" works for one direction only. Sway moves the arm and the boards together (both are on the same top), so it is a wobble and a vibration issue more than an accuracy one. **Recommendation: the 8-board version (4 braces) plus the long side against a wall; add the 9th board (4 more braces) if the racking test below shows more than 2 mm along the length.**

**Platform roll stiffness (D rail on this table, 4 EMT trucks, plank included):**

| table under the saddles | support stiffness | roll K |
|---|---|---|
| bare OSB | 0.06 to 0.09 N/um | **about 360 to 500 N.m/rad (too soft)** |
| stringers on edge, span 806 mm, ends nailed or screwed (1 N/um per nail) | 1.25 N/um | **about 2,000 N.m/rad** (1.6 x the sim's 1,210) |
| stringers with stiff (glued) ends | 1.8 N/um | about 2,100 |
| a perfectly rigid table (the ceiling: the truck's own 0.53 N/um) | infinite | 2,570 |

The 6,500 N.m/rad figure of the first merge proposal is not reachable: the truck's own 0.53 N/um (thin tube wall) caps the whole system at 2,570 even on a rigid table. Tipping: 54 kg on a 1.18 m leg span, the arm treated as external 29 N.m plus 23.5 N.m of reach: safety factor 6 (it does not tip; the arm's torques are internal). Sag of the rails between the corner legs under the table's own weight: a few mm, smooth (tube and table bow together).

## 4. Cut list for the associate (Home Depot Emeryville; all straight crosscuts; measure from a factory end; the saw kerf is about 1/8 in and allowed for)

| board | cut | you get | cuts |
|---|---|---|---|
| 2x4 x 92-1/4 #1, #2 | none | 2 rails, 92-1/4 in | 0 |
| #3, #4 | 44-3/4 in, then 44-3/4 in again | 2 joists each, 44-3/4 in (2-1/2 in scrap): 4 joists | 2 each |
| #5, #6 | 28 in, 30-1/4 in, 28 in | 3 stringer pieces each (about 5-1/2 in scrap): 28 / 30-1/4 / 28 in | 3 each |
| #7 | 29-1/2 in, three times | 3 legs, 29-1/2 in (3-3/8 in scrap) | 3 |
| #8 | 29-1/2 in once, then 15 in four times | 1 leg and 4 knee braces, 15 in (2-1/4 in scrap) | 5 |
| OSB sheet | none | | 0 |
| (separately) 2 x 2 ft 3/4 in sanded plywood panel for the plank | 17-3/4 in off the 24 in side, then the 6 in rip | 1 piece 17-3/4 x 6 in; the 6 in rip is under many stores' 12 in minimum: ask, or cut that one at home | 1 to 2 |

**Stud cuts: 18** (their plan: 14 including the 4 on the rails and sheet). Conduit: both 10 ft tubes cut to 92 in with the tubing cutter at home (or a hacksaw and a file, the shopper's cheaper swap); 8 ft pieces do not fit an 8 ft bed, the 10 ft flatbed is fine.

## 5. Parts and what they cost (real listings where the shopper has them; the full list is `simul_table_parts.yaml`)

| line | spec | qty | listing (Emeryville, 12-05) |
|---|---|---|---|
| OSB 7/16 in 4 x 8 | top, whole | 1 | #386081, $13.63 |
| 2x4 x 92-1/4 in #2 fir | frame, stringers, legs, braces | **8** (their plan: 6) | #00418, $3.65 each (the 8 ft #441317 is $3.75) |
| 10d (3 in) vinyl-coated common nails, 1 lb | frame and top | **2 boxes** | #10CTDC1, $7.37 each |
| #8 x 1-1/2 in star flat-head screws | saddles to the table (28) + spares | 1 box | #117334, $13.98 (203 pieces) |
| Titebond 8 oz | frame joints (optional) | 1 | #5063, $3.98 |

**Why 2 boxes of nails:** their count is 58 nails for 6 boards and the 1 lb box holds about 60. This merge adds 24 nails (stringer ends, 2 per end, into end grain), 16 (4 braces, 2 per end) and 12 more on the single top sheet: frame joints 8 + 12, corner legs 16, stringers 24, braces 16, top 12 = **88 nails**, so 2 boxes (about 120). Everything else of the rail is in the YAML.
**Totals (before / with the 10.5 % tax):** their plan 6 boards: $42.90 / $47.40. This merge, 8 boards and 2 boxes of nails: 13.63 + 29.20 + 14.74 = $57.57 / **$63.62**; with the 9th board for 8 braces $61.22 / **$67.65**; glue +$3.98 optional. **It cannot be under $50 with the stringers** (the real listing prices make 8 boards + sheet + one box alone $50.20 before tax); the table is under $50 only as their 6-board plan, or if the sheet is a cull-cart find at no more than $8.67 and one box of nails suffices (screws for the stringer and brace joints instead of nails costs more, a $9.58 box of #8 x 3 in).

## 6. Assembly (their steps, changed only where the rail needs it; the frame is built upside down on a flat floor)

Positions are along the rails from one end, x = 0.
1. **Rails:** two 92-1/4 in boards on edge, 47-3/4 in apart (outside); mark joist centres at x = 30-1/4 and 62 in on the inside faces (their plan).
2. **End joists** (8 nails) flush with the rail ends; **middle joists** (12 nails, 3 per end) on the marks. Square it: diagonals 103-7/8 in.
3. **Stringers:** on edge between the joists, centred 41 mm either side of the middle line (inside faces at 22 mm and 60 mm from it): pieces 28, 30-1/4 and 28 in, 2 nails through each joist into each piece end (24 nails); a bead of glue first if you have it. Their top edges flush with the rails.
4. **Corner legs** (16 nails, their step 5) in the 4 inside corners, wide face against the rail. **No middle legs.**
5. **Knee braces:** one 15 in brace from each leg to the end joist at about 45 degrees (square ends, lapped, 2 nails each end: 16 nails). The 4 more along the rails if you take the 9th board.
6. **Flip it, then the top** (12 nails): one sheet, centred so it overhangs 1-3/4 in at each end, long edges flush with the rails; 3 nails into each of the 4 joists. Check flatness of the two rail strips (y = +-41 mm, +-30 mm) with the straightedge: flat to 1 mm; sand or shim if not. **Racking test:** push 50 N (a luggage scale) at a top corner both ways; across should move under 1 mm; along under 2 mm, else the 9th board.
7. **Saddles:** 2 x #8 x 1-1/2 in through the sheet into a stringer or joist, at the x positions above (pre-drill 3 mm). **Rail and platform:** `SIMUL_RAIL_OPTION_D.md` steps 4 to 12 with the tubes cut to 92 in (stroke 2,069 mm: 92 in minus 2 x (stop 30 + truck half-length 107 mm), enough for first to last board centres at about 1,740 mm).

![merged table drawing](simul_table_merged.png)

## 7. E sketch (for the record)

Skin 18.3 mm plywood top with a 50 mm gap, deck 2x4s 84 mm apart under it, 3/4 in steel angle (top leg on the skin, vertical leg down the gap face) as running and guide surface, 1/2 in x 1/8 in flat bar under the skin's overhang as the hold-down surface; a printed cap (rides the angles on 608 bearings in preload slots, guide bearings on vertical M8 axles) and keel (stem through the gap, foot with the hold-down bearings under the skin) at two stations; platform slides in from the table end. The two printed parts exist and check watertight; the preload screw details for the guides are not designed, and the 4-point support needs a rocker on a warped table.

## 8. Open items

1. Real Home Depot listings, stock and sizes (separate agent); the store's cut rules and conduit cutting.
2. Table weight, joint stiffness and sheet flatness are assumptions: the racking test (section 3) is the check.
3. D's own open items (`SIMUL_RAIL_OPTION_D.md`): untested truck, 2 mm clearances, roll stiffness 2,600 estimated, servo horn pattern (#400).
4. The 383 mm saddle pitch (tube span) is one stringer-screw per 2x4 face; check the screws do not split the stringer's edge (pre-drill 3 mm).

## 6. More end travel for board 1 (and 4): conduit overhang or a 10 ft table (Refs #345; DRAFT, ESTIMATES)

**Why:** the first board's station (board center - 170 mm = x 92 mm) is 93 mm short of the flush travel limit of 185 mm (92 in tube, 30 mm stop, 107 mm truck half-length), so the carriage clamps to the end stop and some end-board squares need a slide beyond the stop (#345 kinematic scans, row 2, shoulder floor -7 deg: board 1 reaches 52/56/59/60/62/63/64 squares at 0/50/100/150/200/250/300 mm of extra end travel; at -55 deg all 64 from 150 mm; the pan axis may sit about 48 mm ahead of the platform center, which shifts every number by that much: `rail_stops.Limits.table(arm_offset_mm, overhang_mm)`). The cause is the end stop, not the fold. Three ways to buy travel, all costed below. "Extra travel" = per end, relative to the flush 92 in tube.

**Overhang (150 or 300 mm per end).** Keep the tube longer than the frame and carry the part that sticks out on a 2x4 outrigger. A bare EMT cantilever is useless: a 384 N tip load (the worst case: 29 N.m arm moment over the 82 mm tube spacing = 354 N, plus 30 N of weight) bends one tube **3.7 mm at 300 mm** (I = 4,693 mm4, E = 200 GPa). So each tube lies on saddles screwed to a **2x4 on edge, 48 in long, under the tube line (y = +-41, the two are 44 mm apart)**: 300 mm outside the end joist and 24 in lapped alongside the end stringer piece, 2 through-bolts 3/8 in about 300 mm apart plus the end joist. Its top is 11 mm (the sheet) below the table top, so the printed saddles there get a 11 mm shorter foot (a printed variant, no purchase). Tube length = 92 in + 2 x overhang (cut 405 mm off a 10 ft tube for 150, 105 mm for 300; the full 10 ft tube gives 352 mm and needs no cut).
- Tip deflection of the outrigger (2x4 on edge, I = 2.23e6 mm4, E 9 GPa, 384 N): **0.02 mm at 150, 0.17 mm at 300** (0.28 mm at 352). The up-and-down difference across the two tubes adds about **2 to 4 mrad** to the platform roll (the table alone is 58 mrad at 29 N.m: +7 % at 300). Root moment 58 / 115 N.m, bolt force 190 / 380 N per bolt (a 3/8 in bolt in fir holds more than 1 kN): fine, ESTIMATES.
- Tipping: platform + arm 6 kg about 250 mm outside the leg line plus the 29 N.m fault torque is 45 N.m against 600 N.m restoring (54 kg, 1.13 m): safety factor 13.
- Extra motion parts: the 5 m belt already listed (O03) is long enough (about 3.5 m needed at 300); +2 printed saddles per tube; end stops move to the new tube ends.

**A 10 ft (3048 mm) table.** The whole conduit stays uncut (10 ft tube, flush with the top at both ends: x 0 to 3048, platform-center travel 137 to 2911 = **2774 mm, +705 mm** (audit 1 minor 7, #593: was +711; the 8 ft table's flush travel is 2069 mm). The 4 boards sit centered, so board 1's station (center 567 - 170 = 397) is 260 mm inside the limit and board 4's is 600 mm inside: with the same -170 mm station rule that is 353 mm more room past board 1 than the 8 ft table has (the 8 ft table is 77 mm SHORT of it).
- Frame: two long rails 10 ft (or an 8 ft board plus a 2 ft board lapped 24 in with 6 screws and glue; no 10 ft listing was read, see prices), 4 end/joist pieces as before plus 3 more cross joists (every 16 in), 3 more stringer pieces per tube line, **the 8-brace version** (both directions: 0.1 mm along, 0.5 mm across per 50 N in the doc's own model; without along-length braces a 10 ft table sways 8.8 mm per 50 N), legs as before plus 2 mid legs on the long side if the rails sag. Top: the 4x8 sheet plus a second 4x8 sheet cut into 2 strips 12 in x 48 in for the ends (seams backed by a joist, nailed every 6 in); the rest of the second sheet is spare. Stiffness: the tubes lie on the table over their whole length (saddles every 400 mm, +4 printed), so the platform roll stiffness is the 8 ft table's (about 2,000 N.m/rad); sway frequency drops with mass (75 kg: about 14 Hz along, 6 Hz across, scaled from the doc's table model by 1/sqrt(m), not re-run). Everything must still pass the doc's racking test.
- Truck: the user's $19 10 ft flatbed (T250, 75 min) fits the 10 ft tubes already, so 10 ft studs (120 in) fit it the same way, with no margin (overall depth 143 in, bed length not stated on the page: ask at pickup).

**Comparison** (price = real Emeryville listings read on 12-05 by the shopper; before the 10.5 % tax; "not listed" = no listing read, NOT estimated):

| | flush (now) | overhang 150 mm | overhang 300 mm | 10 ft table |
|---|---|---|---|---|
| Board 1 squares at -7 deg (#345) | 52/64 | 60/64 | 64/64 | 64/64 (353 mm extra) |
| Board 1 at -55 deg | below 64 (64 from 150 mm) | 64/64 | 64/64 | 64/64 |
| Board 4 (arm faces +x, station -170) | already has 245 mm of slide room past its station | 395 mm | 545 mm | 600 mm; no #345 scan yet |
| Extra purchases | none (tube cutter $34.98 is in the base list) | 2 boards 2x4x8 #441317 $3.75 = **$7.50** + 8 carriage bolts 3/8 in x 4-1/2 with nuts and washers (not listed) | same $7.50 + bolts (not listed) | 7 more boards 2x4x8 #441317 = $26.25, 1 sheet OSB #386081 $13.63 (Aisle 22 Bay EC1), 1 box 10d nails #10CTDC1 $7.37: **$47.25**, minus the tube cutter not needed ($34.98): **net +$12.27**; 10 ft studs: not listed |
| Printed | 2 saddles per tube + short-foot saddles | 4 more + short-foot saddles | 4 more | 4 more |
| Build steps added | cut tube; | 4 outriggers (2 crosscuts each board), 8 bolts, tube longer, stops moved | same | 7 more cuts, a 2 ft longer frame, 3 more joists, seam strips, 2 more braces, bigger table to move |
| Stiffness | 2,000 N.m/rad roll | + 0.02 mm tip, +1-2 mrad | + 0.17 mm tip, +3-4 mrad | same as now, sway 6 Hz across |
| Risk | station clamped, slides | bolts to the end joist (check the lap) | same, bigger moment | most material, the 10 ft table must pass the racking test |

**Superseded by section 7 (user chose the 10 ft table, 12-05): the 10 ft cost in the table above is the first estimate; section 7 has the final list and totals.**

**Row 1 (board 0 of the layout, 57 mm board, kinematic carriage scans, 12-05 22:14; both rows now measured).** Squares of 64 that board 1 reaches at the king grasp height, by the arm mount offset m (pan axis minus platform center; today +48) and the extra travel e per end, dy -5 (dy +10 within 1-2 squares of it):

| floor | m = +50, e = 0 | m = 0, e = 0 | m = 0, e = 150 | m = 0, e = 300 | m = -150, e = 0 | m = -150, e = 150 |
|---|---|---|---|---|---|---|
| -7 deg | 49 | 54 | 61 | 64 | 61 | 64 |
| -55 deg | 51 | 58 | 64 | 64 | 64 | 64 |

So at today's mount board 1 of row 1 reaches only 49-52/64 with no extra travel (the same as row 2's 52 at m = 0); 150 mm of extra travel with m = 0 gives 61/64 at -7 (row 2: 60/64), 300 mm gives 64/64. The 10 ft table (353 mm) therefore reaches all 64 on both rows at -7 and -55 for every mount offset in the scanned range. Mounting the arm 150 mm toward -x of the platform center (m = -150; the pan axis behind the platform center) is the cheapest alternative: 61/64 at -7 with no extra travel, 64/64 with the 150 mm overhang. Raw lines: dibs job 11876 (peak 317 MB); table script `ik_chess/scripts/offset_overhang_table.py` (PR #513). Board 4 never binds (#345).

**Not done / unknown:** the 300 mm figure assumes the outrigger bolts hold (estimate; a bench test with 400 N on a prototype end is the check, add to #400); the arm-mount offset (+48 mm?) is not measured; board-4 reach numbers are not on #345; prices of 10 ft studs, carriage bolts and a second OSB sheet's cut (the shopper's browser is needed: Home Depot blocks plain fetches here); the 10 ft sway and sag were scaled, not re-run through `table_model.py`.

## 7. DECIDED: the 10 ft table, one store trip (user, 12-05 "yes 10ft table"; "no shoulder change" is NOT VERIFIED, see #593)

Replaces the 8 ft build of sections 1 to 5 where they differ; everything else (rail D, trucks, saddles, platform) is unchanged. Prices: only listings read on homedepot.com for store #627 on 12-05 (`shopper/final_list.md`); anything not read says **CHECK IN STORE**. All numbers about stiffness are ESTIMATES from `table_model.py` scaled by hand; the racking test below is the check.

### 7.1 The design (3048 x 1219 mm top, frame 116-1/4 x 47-3/4 in)
- **Top:** the 4x8 OSB sheet (7/16) in the middle plus two 12 x 48 in strips, one at each end, cut from a SECOND sheet. Total 120 in. Seams at 12 in from each end, each over a joist (below). Nail the sheet edges 3/8 in in, every 6 in; the strips are the 2 ft that give the extra travel.
- **Rails (long members):** two 92-1/4 in boards, each continued by a 24 in piece butted on a joist, with a 21 in sister board nailed on the face across the joint (10-1/2 in each side), 6 nails per side: 116-1/4 in. If Emeryville stocks 10 ft #2 2x4s (CHECK IN STORE; none was read), use two of those instead and skip board 3 below; the price then changes, so do not buy them without re-adding the list.
- **Joists:** 9 pieces 44-3/4 in on edge between the rails: 2 at the ends, then one under each seam (10-1/8 in from the frame end) and every 16 in between them (7 joists at 10-1/8, 26-1/8, 42-1/8, 58-1/8, 74-1/8, 90-1/8, 106-1/8 in). Pitch 16 in, the 7/16 OSB's span rating.
- **Stringers** (under the tube lines y = +-41 mm): short blocks of 2x4 on edge between the joists, 8 per line: 6 of 14-1/2 in and 2 of 7-7/8 in. Every saddle screw lands on a block or joist (check the screw positions against the block ends at assembly, as in section 2).
- **Legs:** 4 corner legs 29-1/2 in as before plus **2 middle legs** under the long rails at the center (a 116 in rail sags about 3 mm under the table's weight without them, about 0.2 mm with them). **8 knee braces** as in the 9-board version (4 across, 4 along the rails).
- **Rail:** two 10 ft EMT tubes, **uncut** (flush with the top at both ends, 0 to 3048 mm); 8 saddles per tube every 400 mm; end stops 30 mm in; platform-centre travel 137 to 2911 mm (+705 mm; audit 1 minor 7); the 5 m belt (O03) covers it (about 3.4 m needed).
- **Racking-test target (before any rail part goes on):** push a long side with 50 N (a 5 kg weight over a pulley, or a spring scale), dial indicator on the top: **<= 0.5 mm along and across**, and **<= 1 mm sag** at mid-span under 100 N on the middle of the top. Estimate for this table: 0.1 mm along, 0.5 mm across, about 14 Hz / 6 Hz (model scaled 1/sqrt(m) for about 75 kg). If it fails: add 2 more 15 in braces from the 33 in left on board 14 and glue the joints (Titebond, optional list).

### 7.2 Shopping list (Home Depot Emeryville #627, 3838 Hollis St; walking order by aisle)
| Aisle/Bay | Item | Model# / Internet# / SKU | Qty | Unit | Line |
|---|---|---|---|---|---|
| 09 / EC1 | Gorilla 0.85 fl oz epoxy (5 min) | 42001 / 100670610 / 757442 | 1 | $5.98 | $5.98 |
| 18 / 013 | Diablo 1-1/2 x 6 in spade bit | DSP2170 / 312953378 / 1005269769 | 1 | $7.97 | $7.97 |
| 20 / 007 | Everbilt M5-0.8 x 40 mm pan head screw, 2 pc | 836611 / 321071559 / 1008004698 | 4 | $1.95 | $7.80 |
| 20 / (ask) | Everbilt M5 stainless flat washer, 4 pc | 864408 | 2 | $2.97 | $5.94 |
| 20 / 008 | Grip-Rite 10d vinyl-coated common nails, 1 lb (count NOT on the tile: this table needs about 170 nails, 3 boxes of about 60; **CHECK the count on the box** and buy a 4th if under 57) | 10CTDC1 / 100159571 / 332577 | 3 | $7.37 | $22.11 |
| 20 / 011 | Everbilt #8 x 1-1/2 in bugle screws, 50 pk (32 needed) | 802682 / 204283332 / 157687 | 1 | $6.87 | $6.87 |
| 20 / 017 | Everbilt 5/16-18 nylon lock nut, 15 pk | 802622 / 204325605 / 141879 | 2 | $4.57 | $9.14 |
| 20 / 019 | Everbilt 5/16-18 x 1 in hex bolt, 50 pk (1 in stock) | 800710 / 204281546 / 504645 | 1 | $11.98 | $11.98 |
| 22 / 001 | 2x4x92-1/4 in #2 premium fir, hand-picked straight | 00418 / 302284244 / 603503 | **14** | $3.65 | $51.10 |
| 22 / EC1 | OSB 7/16 4x8, whole, flat | 386081 / 202106230 / 386081 | **2** | $13.63 | $27.26 |
| 27 / 003 | ProWood 23/32 in 2 x 2 ft sanded plywood panel (the plank) | 109121 / 202093835 / 300950 | 1 | $15.98 | $15.98 |
| 45 / 003 | Wheatland 3/4 in x 10 ft EMT, no couplings, **not cut** | 0550110000 / 202068040 / 203114 | 2 | $14.84 | $29.68 |
| | **Subtotal / tax 10.5 % / total** | | | | **$201.81 / $21.19 / $223.00** |

Dropped from the 8 ft list: the $8.47 hack saw (the tubes stay uncut). Versus the 8 ft list ($171.03 / $188.99): **+$30.78 before tax, +$34.01 with tax** (+5 boards $18.25, +1 sheet $13.63, +1 box of nails $7.37, -$8.47 saw). Not needed any more, so not bought: a tube cutter.
Optional (own it? skip): sanding sheets 08/019 SHTR80-PGP-6T $6.98, Titebond 5063 $3.98 (09/EC1), HDX 24 in bungee JBS24JUM $3.28 (15/008), Stanley 48 in level 42-470 $14.97 (16/014), total $29.21 + tax; the level is the straightedge for the rail strips.
**CHECK IN STORE (not read, not priced):** a handsaw, only if the store refuses to rip the 6 in plank or to cut the 12 in OSB strips; 10 ft 2x4s (swap above). Ship-to-store M3 screws as in the 8 ft list ($14.28, +tax $15.78, buy online now).
**Truck:** 10' flatbed T250, $19.00 per 75 min (Emeryville Rental Center #627, (510) 450-8418): carries the 10 ft tubes, the two sheets and the 92-1/4 in boards; plan the 42 cuts so the 75 min are not spent at the saw (ask for the cuts before renting, or rent after).

### 7.3 Store cut list (straight crosscuts from a factory end, kerf 1/8 in; **ask the associate, 42 stud cuts exceed a courtesy allowance**)
| Board (#00418) | Cuts | Result |
|---|---|---|
| 1, 2 | none | the two rails, 92-1/4 in |
| 3 | 24, 24, 21, 21 in (3 cuts) | 2 rail extensions + 2 sisters |
| 4, 5, 6, 7 | 44-3/4 then 44-3/4 (2 cuts each = 8) | 8 joists |
| 8 | 44-3/4, then 4 x 7-7/8 (5 cuts) | the 9th joist + 4 end stringer blocks |
| 9, 10 | 6 x 14-1/2 in (6 cuts each = 12) | 12 interior stringer blocks |
| 11 | 29-1/2 x 3 (3 cuts) | 3 legs |
| 12 | 29-1/2, then 4 x 15 (5 cuts) | 1 leg + 4 knee braces |
| 13 | 4 x 15 (4 cuts) | the 4 along-the-rail braces |
| 14 | 29-1/2 x 2 (2 cuts) | the 2 middle legs |
| OSB sheet 1 | none | |
| OSB sheet 2 | 12 in, then 12 in more (2 cuts across the 48 in width) | the 2 end strips 12 x 48 in (the 72 in rest is spare; 12 in is at the usual minimum cut width: ask) |
| Plywood 2 x 2 ft | 17-3/4 in off, then a 6 in rip | the plank 17-3/4 x 6 in (the rip is under the 12 in minimum: ask, else cut at home) |
At home: nothing on the tubes (uncut, deburr the ends with the sanding sheet). 42 stud crosscuts plus 2 OSB and 1-2 plywood cuts.

### 7.4 Online parts to order NOW (not Home Depot; links as in `shopper/final_list.md`)
| Part | Listing | Price | Link |
|---|---|---|---|
| 608-2RS bearings, 30 needed | 2 x "20 Pcs 608 2RS Ball Bearings" (40), eBay, free delivery | $17.98 | https://www.ebay.com/itm/800360611429 (alt: (30) 608-2RS $19.25, https://www.ebay.com/itm/304929606084) |
| STS3215 servo (carriage drive, ID 7) | Seeed Studio STS3215 30KG serial servo | $22.00 + shipping at checkout | https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html (alt eBay $42.99 + $7.99: https://www.ebay.com/itm/277573408603) |
| GT2 belt 6 mm, 5 m (+ 5 pulleys bundled) | FULARR 5M GT2, eBay, free delivery 2-4 days | $31.99 | https://www.ebay.com/itm/237169384020 |
| 3 m 3-pin servo cable | not found as a real 3 m listing | | use the arm's spare cable |
Online total $71.97 + servo shipping. **Whole build:** $223.00 (Home Depot, tax in) + $71.97 + $19.00 truck = **$313.97**, plus the optional items ($32.28 with tax), the M3 screws ($15.78), servo shipping and the cable.

### 7.5 If the conduit bench test fails at home
Return the two 10 ft EMT to the store (receipt, uncut: that is why they stay uncut) and switch to 3/4 in rigid or IMC conduit (OD 26.7, wall about 2.3 mm, 4 times stiffer per truck; the truck file takes `TUBE_OD`). **The IMC item number and price were not read: CHECK IN STORE.** Rigid conduit is 10 ft too and fits the flatbed.
