> **Superseded for the build by docs/SIMUL_BUILD_GUIDE.md (#591, tracked in #593); this doc is history.**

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
