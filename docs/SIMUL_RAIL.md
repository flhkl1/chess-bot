# Simul rail: 8 simultaneous games on FIDE boards (issue #202, PR #203)

## Start here (2026-11-23)

**Plan, in one paragraph.** Only the **long arm (+140/+150)** can play 50-60 mm FIDE squares (stock tops out at 27-31 mm, extended at 40-45 mm, with or without a rail). Build **one row of 8 boards on two 8 ft x 30 in folding tables end to end** (4.88 x 0.76 m, four boards per table, the table joint between boards 4 and 5). A **4080 aluminium beam (4.5 m) is the rigid spine**; it stands on **8 flat-bar cross-bars that span the full table width and are C-clamped to both long table edges** (16 clamps), each cross-bar levelled on four M8 feet, so the beam stays straight across the table joint and table height steps. On the beam: **two MGN15H rails 60 mm apart**, a 300 x 190 x 6 mm aluminium carriage plate on four blocks, the arm base 82 mm above the table, driven by a **GT2 belt + NEMA17** on a **BTT SKR Mini E3 V3** over USB serial, with two end switches and a drag chain. The carriage only moves **between** boards (one stop per board, 4,046 mm stroke); the arm is parked or in a carry pose while it moves. A round of 8 moves takes about 12 minutes, set by the arm (80 s per move), not by the rail.

**Table choice (section 3b).** Two **Lifetime 8 ft commercial folding tables (model 22980/2980, 39.9-41.2 lb each, listings $140-239)**, or two used 8 ft folding tables from Craigslist (live listings read today: **Lifetime 8 ft $50 in Dublin, Parker 8 ft $40 in Campbell**; search link in section 3b). Add **one 25 lb sandbag per table** (tip safety factor 2.4 in the worst fault, 1.5 without) and rubber pads under the legs.

**BOM total (section 12): about $1,890 with two new tables, about $1,680 with Craigslist tables (range $1,500-2,300). THIS IS A GUESS** (Amazon blocks price reads here; per-line estimates are in the BOM and are not checked prices; the tables' prices are listing snapshots).

**What you must approve:** (1) the plan and the one-row layout on two folding tables; (2) buying or finding the two tables (Craigslist link below) and clamping to their edges (no drilling); (3) the BOM purchase (about 20 line items, none ordered); (4) printing the 6 small PLA parts (belt clamps, idler brackets, motor mount, end-stop flags; all fit both beds); (5) cutting and drilling the 6 mm aluminium plate and 8 flat bars by hand (a jig is not made yet); (6) **no clocks** in the simul (default). **Not yet true:** the planner clearance check on this layout, a real belt and rail test, the long follower's own calibrated pan range. Nothing here has run on a real rail.

Files: this document; `docs/simul_rail/` (results); `hardware/simul_rail/` (parts, `layout_one_row_two_tables.json` = every position for the renderer).

**Status (2026-11-22): PLAN FOR THE USER'S APPROVAL, NOT A BUILD SPEC. Nothing is bought or printed.** The design is computed against stated assumptions (section 10); the table's length, width, top thickness and material are not known yet (main is asking the user), so every table-dependent number is shown as a function of the table. Open problems are listed in section 11. Nothing here has been run on the real rail (it does not exist); the sim numbers are real MuJoCo results, the rail numbers are closed-form from catalog data.

Scripts and data behind every number (all in this branch):

| what | file |
|---|---|
| radial reach bands, stops-per-board analysis | `ik_chess/scripts/rail_reach.py` -> `docs/simul_rail/bands/*.json`, `docs/simul_rail/reach_rows.json` |
| base wrench of the three arms (static, swing, carriage accel, stall, human push) | `src/robot/analysis/structural/simul_loads.py` -> `docs/simul_rail/loads_*.json` |
| layouts, travel time, block reactions, anchor loads | `ik_chess/scripts/simul_rail_calc.py` -> `docs/simul_rail/layout.json`, `rail_loads.json`, `anchor.json` |
| printed parts and carriage plate | `hardware/simul_rail/tools/build_rail_parts.py` -> `hardware/simul_rail/stl/`, `parts_check.json`, `drawings/rail_parts.png` |
| tests | `ik_chess/tests/test_simul_rail_calc.py` |

## 0. Summary

1. **Only the long arm (+140/+150) can play FIDE squares (50-60 mm).** The stock arm tops out at 27-31 mm squares and the extended arm (+50/+50) at 40-45 mm, with or without the rail. The rail adds side-to-side reach, not depth, and depth is what limits them. So the rail is built for the long arm; the stock and extended arms are not simulated in depth for tipping beyond the loads table.
2. **The rail's job is moving between boards, not reaching within one.** With the long arm and a base 40-60 mm above the table, one rail stop per board already covers every square of a 50-60 mm board with margin (section 2), so the carriage never moves while holding a piece. The rail also widens the reach margin by 12-17 mm over a fixed base, which is the difference between feasible and not on 60 mm squares at a low base.
3. **Layout:** one row of 8 needs about 4.15 m of rail and a table about 0.76 m deep; two rows of 4 facing with the rail between need about 2.0 m of rail and a table about 1.4 m deep (the base must turn 90 degrees to the rail). A round of 8 moves takes about 12 minutes either way because the arm move (80 s today) dominates; rail travel is under 3 % of it. The table decides the layout.
4. **Rail:** twin MGN15H miniature rails, 60-120 mm apart, on 100 x 10 mm aluminium flat bar on a 4080 T-slot beam, driven by a GT2 6 mm belt and a NEMA17 on the carriage, controlled by a BTT SKR Mini E3 V3 over USB serial. Block loads are tiny (static safety factor above 40 in the worst case), so the **rail spacing is set by stiffness, packaging and the table anchor, not by strength**; recommendation S = 60 mm (rails 6 cm apart on one 100 mm bar), range 60-120 mm (section 4).
5. **Tipping/anchoring:** the carriage cannot tip off the rail (blocks capture it); the failure modes are the beam lifting off the table (solved by cross-bars clamped at both table edges, under 2 kgf per clamp) and the light folding tables tipping or sliding (16-19 kg each: one 25 lb sandbag per table and rubber leg pads give tip SF 2.4 and sliding SF 1.7 per table in the 29 N.m fault case; without them 1.5 and 1.06). See sections 3b and 4.4. Today's C-clamp mount of the long base needs 86-93 kgf per clamp in the same case.
6. **Dynamic checks (section 6b-6d):** a hop of one board pitch with a piece in hand loads the arm and rail by under 4 N.m, saturates no servo and holds the piece with a safety factor of at least 5 in an e-stop, provided the arm is in a compact carry pose (fully extended across the rail it deflects 17-38 mm); power-off falls hit gently (0.2 m/s, impulse 0.1-0.2 N.s) and knock pieces over, with an upright-arm fall loading the base by 12-19 N.m; the real calibrated pan range (-114.9 to +119.9 degrees) makes the two-row layout feasible with 4 stops per board.
7. **Calibration** is per stop: the rail only supplies a coarse position; the wrist camera measures each board's pose and surface at every visit through the `BoardSurface` interface, so table offsets and uneven floors are absorbed there (section 7).

## 1. "Regular, extended, long" in this repo

| name | repo config | links | source |
|---|---|---|---|
| regular | `stock` | stock | stock SO-101 follower; `ik_chess/ik_chess/scene.py` `ARM_PRESETS["short"]` |
| extended | `ext:50,50` (rabhishek100 Extended SO-101) | +50 mm upper arm, +50 mm forearm (165/185 mm) | arm-choice study #31, `src/robot/arms/README.md` ("Answer: the Extended SO-101"), `scene.py` comment "extended = +50/+50 mm (#31)", `geometry.py` `default_square` ("extended 40 mm") |
| long | `ext:140,150` | printed kit, upper arm +140 mm, forearm +150 mm | `AGENTS.md`, `hardware/so101_extended_print/LENGTHENING.md` |

All three reuse the same wrist and gripper, and the team's measured wrist housing (Jack's global-shutter camera on its L-bracket) in all sims; no camera or mount change is proposed anywhere. The mapping is not ambiguous.

## 2. Reach on FIDE boards (the tightest constraint)

**Method.** For each arm, set (`fide_c02`: 95 mm king, `wood_war_admiral_44`: the tallest, 112 mm king) and base height, `rail_reach.py bands` runs the repo's point IK (`matrix_check.radial_bands`: tilt at most 15 degrees, wrist at least 3 degrees inside its stop, grasp height from the measured piece profile, plus 35 mm above it) straight ahead of the pan axis and records the radial interval in which each of the six piece types can be grasped. Pieces are at real absolute size (never scaled with the board). Board top 20 mm, border 25 mm, no hinge gap (assumptions). The pan axis must be at least border + 50 mm from the near playing edge (the repo's housing rule). `rail_reach.py analyse` then asks, for squares of 50, 55, 57 and 60 mm: with the pan axis at the stop's lateral position, is every square's distance inside every type's band, and by how many mm (the margin, maximised over the gap between rail and board)? Stops per board: 1 (equals a fixed base), 2, 4 or 8 (one per file). This is reach only, not clearances; the planner's collision check on rail layouts is still to do (section 11).

**Reach bands (king, mm from the pan axis), fide_c02:**

| arm | base height 5.5 mm | 40 mm | 60 mm |
|---|---|---|---|
| stock | 120-285 | 90-310 | 65-315 |
| extended | 95-400 | 75-410 | 50-415 |
| long | 95-600 | 70-605 | 65-610 |

The 8 ranks of a board of square s need an interval of 7 s (350 mm at 50 mm, 420 mm at 60 mm) plus the 75 mm minimum gap and half a square. Only the long arm has such an interval.

**Largest all-green square (every square, every piece type, margin > 0), fide_c02:**

| arm | base height | fixed base (1 stop) | rail, 8 stops per board |
|---|---|---|---|
| stock | 5.5 / 40 / 60 mm | none / 25 / 29 mm | none / 27 / 31 mm |
| extended | 5.5 / 40 / 60 mm | 37 / 41 / 41 mm | 40 / 44 / 45 mm |
| long | 5.5 / 40 / 60 mm | 63 / 64 / 64 mm | 69 / 70 / 70 mm |

**Verdict for FIDE (50-60 mm squares):** long arm only. Stock misses 50 mm squares by about 140 mm (best case), extended by about 35 mm. The stock result agrees with the reach agent's earlier finding that the stock arm runs out of margin around 30 mm squares; the extended result agrees with the repo's own `default_square` (40 mm). The rail changes these by 2-6 mm of square size, because it adds lateral and not radial reach.

**Long arm margin (mm; smallest distance of any square from its band edge; fide_c02; gap to the near edge chosen best):**

| square | base 5.5 mm: 1 / 2 / 8 stops | base 40 mm: 1 / 2 / 8 stops | base 60 mm: 1 / 2 / 8 stops |
|---|---|---|---|
| 50 mm | 56 / 67 / 70 | 73 / 85 / 88 | 78 / 90 / 93 |
| 55 mm | 36 / 50 / 53 | 53 / 68 / 70 | 58 / 73 / 75 |
| 57 mm | 29 / 43 / 45 | 46 / 61 / 63 | 50 / 66 / 68 |
| 60 mm | 16 / 33 / 35 | 34 / 50 / 53 | 39 / 55 / 58 |

Tallest set (`wood_war_admiral_44`, 112 mm king) at 60 mm base, 1 / 2 / 8 stops: 57 mm squares 31 / 46 / 48 mm (the reach agent's fixed-base 31.0 mm is reproduced exactly); 60 mm squares 19 / 35 / 38 mm.

**Reading.**
- One stop per board works for every FIDE size with at least 16 mm of margin at the plain 5.5 mm base and at least 31 mm with the tallest set at a 60 mm base. So no stock-style within-board carriage motion is needed.
- The base-height lever of the reach agent (about +5 mm per 10 mm) shows again: 5.5 -> 60 mm gives +21 to +22 mm, and 60 -> 80 mm a further +7 to +10 mm (run at 80 mm: fide_c02, 57 mm squares, 1 / 2 / 8 stops: 58 / 73 / 75 mm; 60 mm squares 45 / 63 / 65 mm; the tallest 112 mm king: 57 mm squares 41 / 56 / 58 mm, 60 mm squares 29 / 45 / 48 mm). **In the folding-table build the actual base height is 82 mm above the table** (stack from the table top: 10 mm cross-bar + 40 mm beam + 10 mm flat bar + 16 mm block (rail + block, catalog height H) + 6 mm plate; an earlier draft said 62 mm because it left out the cross-bar and the flat bar), and it **helps**: the 80 mm run is the closest measured case (largest square 64-65 mm). If a lower base were wanted, drop the cross-bar (72 mm) or use a 4 mm plate (80 mm); nothing needs to change for reach.
- Tilt 15 degrees is the project's hard limit; the margins above are reach only and do not include the 4-5 mm calibration plus up to 13 mm droop errors the reach agent quotes; the margin at 57 mm / 60 mm base (50-68 mm) covers them.

## 3. Layout options (long arm)

Assumptions: border 25 mm, 30 mm clear between boards, carriage plate 300 mm, 50 mm margin at each end, trapezoid carriage profile 0.5 m/s and 1 m/s2, 80 s per chess move (today's real speed, `ik_chess/docs/REAL_ROBOT.md`) plus 10 s for a wrist-camera look, one stop per board. Captured pieces and spare queens go to a small tray on the carriage, not to a tray per board (a tray per board adds about 125 mm per board and about 1 m to the one-row rail).

| square | layout | stroke | rail length | table needed (depth x length) | rail travel per round |
|---|---|---|---|---|---|
| 50 mm | one row of 8 | 3.36 m | 3.76 m | 0.70 x 3.84 m | 17 s |
| 50 mm | 2 rows of 4 facing | 1.44 m | 1.84 m | 1.30 x 1.92 m | 8 s |
| 57 mm | one row of 8 | 3.75 m | **4.15 m** | 0.76 x 4.29 m | 19 s |
| 57 mm | 2 rows of 4 facing | 1.61 m | **2.01 m** | 1.41 x 2.14 m | 8 s |
| 60 mm | one row of 8 | 3.92 m | 4.32 m | 0.78 x 4.48 m | 20 s |
| 60 mm | 2 rows of 4 facing | 1.68 m | 2.08 m | 1.46 x 2.24 m | 9 s |

(`docs/simul_rail/layout.json`; table depth = board with border + gap to the pan axis (100 mm) + carriage half-depth; for two rows both boards plus the carriage zone.) A full round of 8 moves takes about 12.3 minutes in both layouts; the rail adds under 3 %. **Rail speed is not a design driver; the arm's move time is.** Opponents will wait about 11 minutes between their moves at today's move speed; this is a property of the arm, not of the rail.

- **One row of 8**: arm faces the boards (pan about 0), the same geometry as today, one stop per board, the carriage is stationary during every move. Needs a long table (about 4.3 m) and, with a joint per 1.5 m rail, three rails per line.
- **Two rows of 4 facing, rail between**: halves the rail, but (a) the base must be mounted turned 90 degrees to the rail, so the boards sit at pan about +-90 degrees of the model's +-110 degree range, leaving only 20 degrees; a single stop per board then fails for the squares far from the stop (pan 90 +- 57 degrees at the nearest rank), so the rail must stop near each target square and the carriage moves between pick and place (with a piece in the gripper: covered by the carriage-acceleration cases in section 6, which are small); (b) the table must be about 1.4 m deep; (c) the real calibrated shoulder-pan range was checked (section 6d): it is -114.9 to +119.9 degrees in the model frame, WIDER than the model's +-110, and with it the layout works with 2 files per stop, 4 stops per board (3 files per stop fail by about 1 degree at the extremes). The carriage plate has the base-frame hole pattern in both orientations (section 9).
- **Better than these?** A turntable on a centre post cannot work: 8 boards around a circle need about 1.07 m of radial reach, the long arm's band tops out at 0.6 m. A rail through the middle of the board would put the base on top of the pieces. A U shaped rail (two rows and an end row) adds corners and no reach. I found nothing better for the long arm; the stock and extended arms would need a different board size (sections 2).

## 3b. Tables: sourcing, and the build on two folding tables

**Fit.** One row of 8 (section 3) needs 4.29 m x 0.76 m of table (boards of 506 mm, 30 mm gaps, 100 mm pan axis to playing edge, carriage zone). **Two 8 ft x 30 in (2,438 x 762 mm) folding tables end to end give 4.88 x 0.76 m**: four boards per table (2,114 mm of boards on 2,438 mm, 162 mm spare at each table end), the table joint falls 324 mm wide between boards 4 and 5, 21 mm of table is left beyond the boards' far border. Depth budget across the 762 mm: 0-65 mm near-edge clamp zone, plate 65-255 mm (rail centre line and pan axis at **160 mm** from the near edge), boards 235-741 mm. Table height assumed 737 mm (29 in; the Lifetime listing says 96 x 30 x 29 in). Two tables side by side (2.44 x 1.52 m) would suit the two-row layout, whose seam would carry the beam; I do not recommend it for the long arm on folding tables (the beam would span the seam with cross-bars 1.52 m long and the carriage plate must be narrower than the 200 mm gap between boards).

**New tables** (listing snapshots read 2026-11-23 through search results; the retailer pages for Walmart and Sam's Club block automated reads (bot check), Lifetime's own page shows no price or weight, so the numbers below are what the search listings state, not checked prices):

| table | size / weight | price seen | link | notes |
|---|---|---|---|---|
| **Lifetime 8 ft commercial folding table, white granite, model 22980 (2980)** | 96 x 30 x 29 in, 39.9 lb (Home Depot), 41.2 lb (Walmart listing) | $150-239 (Home Depot snapshots: $239 list, $179, $150-160); Walmart $137.70-179; Lifetime's site $140 | https://www.homedepot.com/p/Lifetime-8-Foot-White-Granite-Plastic-Folding-Table-Commercial-22980/322437114 ; https://www.lifetime.com/lifetime-2980g-8-foot-folding-table-commercial-grade (page confirms UV-protected HDPE top, powder-coated steel frame; no price shown) | **recommended**: rigid top (legs fold, the top does not), steel frame, flat |
| Staples 8 ft heavy duty plastic folding table (79233 / 54273) | 96 x 30 in, about 36.2 lb | $79.99 (one Staples listing; others $89.99-139.99, Best Buy $109.67) | https://www.staples.com/Staples-8-Fold-in-Half-Folding-Table/product_470962 | **fold-in-half**: a hinge at mid-length, so a step and flex at the middle of each table: workable for the beam on cross-bars, but not recommended |
| COSCO 8 ft fold-in-half banquet table | 96 x 30 in | $120-128 (Target, Walmart listings) | https://www.target.com/s/cosco+folding+tables+6+foot?Nao=72 (search page) | fold-in-half, as above |
| Lifetime or COSCO 6 ft fold-in-half | 72 x 30 in | $55-75 (Walmart $54.97, Sam's Club $59.98-74.87) | search listings only | three 6 ft tables (5.5 m) would be needed for 4.29 m of boards: more joints, no saving |
| Costco | Lifetime 6 ft / 8 ft fold-in-half | **price not readable** (only Costco.ca / .co.uk pages returned) | https://www.costco.com/p/-/4000390113 | check in the warehouse |

**Craigslist, SF Bay Area (readable today).** Open: **https://sfbay.craigslist.org/search/fua?query=folding%20table** (furniture, all; add `&max_price=80` for a ceiling, or search `8%20ft%20folding%20table`). Read on 2026-11-23, 51 results; the 8 ft ones: **Lifetime 8 ft folding table, 96 in x 30 in, $50, Dublin / Pleasanton / Livermore** (https://www.craigslist.org/view/d/dublin-lifetime-ft-folding-table-96in/a1As7eHK4nsN83QC5KB9VL); **Parker 8' rectangular plastic folding training and event table, $40, Campbell** (https://www.craigslist.org/view/d/san-jose-parker-rectangular-plastic/kfRRyKWs6wSc437T5ZW8kk). Others seen: 6 ft folding tables $30-40 (Palo Alto, Lafayette), "Long Folding Tables (2)" $60 (Berkeley, size not stated), 20 used 5 ft round banquet tables at $50 each (San Jose; round, not usable). Listings change daily; no personal details were used in the queries. **Check before buying:** a flat rigid top (not the hinged fold-in-half type), no sag, weight (the Parker and Lifetime tables are 36-41 lb class), and that the edge lip is about 38 mm thick for the 4 in clamp.

**Cost.** Two new Lifetime 22980: about $280-480 (snapshots); two used 8 ft tables: about $80-100.

**Design on two folding tables (the geometry is in `hardware/simul_rail/layout_one_row_two_tables.json`; `tools/layout_geometry.py` derives and checks it).**
- **The beam is the spine, not the tables.** The 4080 beam (4,500 mm, three 1,500 mm pieces, x from 190 to 4,690 mm along the table pair, centre line 160 mm from the near edge) carries the rails and ties the two tables together; it rests on **8 cross-bars** (100 x 10 x 762 mm flat bar) at x = 300, 950, 1,600, 2,160 | 2,720, 3,380, 4,040, 4,600 mm (the table joint is at 2,438 mm; no cross-bar spans it, the beam spans the 560 mm between the two cross-bars beside it). Each cross-bar stands on four M8 levelling feet (x +-35 mm from the bar centre, y = 60 and 702 mm); the beam is levelled on those feet, so table height steps (at the joint and between tables) and flex are absorbed there. After levelling, each cross-bar is clamped.
- **Clamps (the answer to "where do they grip"): 2 per cross-bar, one at each long table edge, 16 in total, 4 in C-clamps.** The lower jaw goes under the table's edge lip (the plastic top is about 38 mm thick at the edge; a 4 in opening takes lip + 10 mm bar + the pad), the screw presses on the top of the cross-bar 10 mm in from its end. The two clamps of one cross-bar are 762 mm apart (not 170 mm), which gives the roll couple its long lever. The near-edge clamps (y about 0-40 mm) stand 65 mm in front of the carriage plate's rear edge (plate y 65-255 mm), so the plate never meets a clamp screw (which stands up to about 100 mm above the bar; the plate is 66 mm above the bar). The far-edge clamps sit 21 mm beyond the boards' far border.
- **Loads on those clamps** (long arm, fault envelope 37.4 N.m including the 90 mm lever): the couple across a 0.70 m span is 53 N (5.4 kgf) if one bar took it all, about 2 kgf per clamp shared by 3 bars. The clamps hold the bars against walking and lift, not against tipping; hand-tight is enough (the 17 kgf of section 4.4 was for the 200 mm foot plate and is superseded).
- **Table tipping and sliding (the real limit).** Each table is only 16-19 kg. With the leg frames about 0.62 m apart across the width (ASSUMED; measure) and the rail 90 mm from the near leg line, fault envelope 37.4 N.m: one table alone has a tip safety factor of **1.5** (18.1 kg), **2.9** with both tables acting together through the beam, **2.4 per table with one 25 lb (11.3 kg) sandbag each** (strapped under the table's centre line to the leg frame). Working set (TCP at most 250 mm up; 15.7 N.m): 3.5 alone, 5.7 with the bag. Sliding on the floor against the 50 N stall force: at mu 0.3 one bare table gives **1.06**, one table with a bag 1.7, both tables with bags (60 kg, joined by the beam) 3.5; **rubber pads under the legs (mu 0.5 or more)** are part of the fix. **Fix specified: one 25 lb sandbag per table under the centre line, rubber pads under all leg ends, the two tables joined by the beam (and optionally a plastic table joiner clip at the joint).** Under 25 kg per table is exactly the case the earlier threshold warned about; the tables' 33-37 kg combined weight clears it only because the beam makes them act together.
- **Drag chain (concrete).** One 15 x 30 mm drag chain (inner size 15 x 30 mm, bend radius 28 mm), about 2.3 m (3 pieces of 1 m, joined), on the **near (rear) side of the beam**. It lies on a shelf of aluminium angle (at least 40 x 40 mm) bolted into the beam's near-face T-slot every 200 mm, shelf top at z = 785 mm (2 mm below the beam top), projecting 60 mm toward the table edge (y 60-120 mm), so the chain (y 75-105 mm, 30 mm wide) runs above the cross-bars and below the plate overhang (plate underside at z = 813). **Fixed end** on the shelf at the beam's middle (x = 2,440 mm, over the table joint), **moving end** on a small bracket under the carriage plate's rear edge (y = 65 mm). Half the stroke (2,023 mm) plus the loop: 2.3 m. The chain carries the servo USB, the wrist-camera cable, the 12 V arm supply and the stepper cable. The shelf angle and bracket are not in the BOM yet (not sourced).
- **End switches** (KW12-3) on the beam's near face at x = 230 and 4,650 mm; the flag on the plate's near edge. **Belt** along the beam centre line between the rails (z about 800 mm), clamped at the two beam ends (x 230 and 4,650), up through the two 14 x 8 mm slots in the plate at dx = +100 and +130 mm and over the 20T drive pulley (dx = +115, shaft along Y) with the NEMA17 on `motor_mount.stl` at the plate's +x end (body on y from 166 to 214 mm, clear of the base frame's footprint).
- **Carriage plate for this build:** `carriage_plate_across.stl`, **300 x 190 x 6 mm** (the earlier 250 mm width was cut to 190 mm: the near edge must clear the clamps, the base frame's rear lugs need 77 mm behind the pan axis; plate y 65-255 mm), arm facing +Y toward the boards, pan axis at the plate centre, base bottom at the plate top. Stack: table top z = 737 mm, cross-bar top 747, beam top 787, flat-bar top 797, rail top 807, block top 813, plate top 819 mm: **base height 82 mm above the table**.

## 4. Rail, carriage, mounting

### 4.1 Rail family

| family | width / block | static load C0, moments (rated) | why / why not |
|---|---|---|---|
| **MGN15H** (Hiwin catalog 2023) | 15 mm rail, block 32 x 58.8 x 16 mm, M3 pattern 25 x 25 mm, rail pitch 40 mm, rail up to 2000 mm per piece | C0 9,110 N; M0X 73.5, M0Y 57.8, M0Z 57.8 N.m | **chosen**: loads here are tiny; cheap, available in 1.5 m kits |
| MGN12H | 12 mm, block 45.4 mm | C0 5,880 N; 38.2 / 36.3 / 36.3 N.m | works for strength; smaller and less stiff, same price class |
| HGR15 (HIWIN-class profile rail) | 15 mm heavy block | C0 about 17-23 kN (listing-dependent, not verified here) | far more than needed; heavier carriage; use if play of the miniature blocks proves a problem |
| SBR16 (supported round rail) | 16 mm | not looked up | lower rigidity, no rated moment capacity; not recommended |
| V-slot wheels | 20 mm | not looked up | wheel preload and play give visible tilt at 0.5 m reach; not recommended |

Source for MGN: `damencnc.com` copy of the HIWIN MGN/MGW product catalog 2023 (tables extracted locally; MGN12H dynamic 3,720 N, MGN15H 6,370 N). Preload classes in the same catalog: ZF slight play 4-10 um, Z0 0-3 um. Cheap Amazon kits are usually the ZF class and unbranded (see BOM caveats).

### 4.2 Twin rails and the spacing

Four blocks at (+-Lb/2, +-S/2) carry the carriage. For a wrench of the arm on its base (F, M about the pan axis, from `simul_loads.py`), the vertical reaction on block i is `R_i = -Fz/4 - Mx*y_i/S^2 + My*x_i/Lb^2` and the lateral load `Y_i = -Fy/4 - Mz*x_i/Lb^2` (`simul_rail_calc.py block_loads`, tested for equilibrium). With the long arm and the pan axis 90 mm above the block plane, for the worst cases:

| case (long arm) | base moment (N.m) | block load at S = 40 / 80 / 120 / 160 mm (N) | static safety factor on C0 (MGN15H) at S = 40 / 120 mm |
|---|---|---|---|
| blocked TCP, envelope (stall 50 N, any height) | 29.2 | 319 / 229 / 199 / 184 | 27 / 42 |
| arm swing (all joints at the planner acceleration limits), working set | 15.2 | 214 / 122 / 91 / 76 | 37 / 74 |

(`docs/simul_rail/rail_loads.json`, Lb = 120 mm, carriage 3 kg assumed.) So **strength does not select S**: a single rail with two blocks would also carry these loads (the roll moment rating alone is 57-74 N.m per block). What the second rail buys is:
1. **Roll stiffness.** Free play c between a block and its rail makes the carriage tilt by about c/S. With c = 10 um (the ZF maximum, the 4-10 um class) and S = 60 mm the tilt is 0.17 mrad = 0.08 mm at 0.5 m reach; with one rail and two blocks Lb apart the play is c/(block width 32 mm) = 0.31 mrad = 0.16 mm... still small. Static tilt is calibrated away per stop (section 7); what matters is the play, and S >= 60 mm keeps it below 0.1 mm at the TCP.
2. **Moment capacity margin** by a factor of about 10 over the need, so a worn or unpreloaded block does not decide the result.
3. **A wide, flat footprint** for the carriage deck: stiff in the plane of the 6 mm plate (plate bending between the block rows is the actual stiffness limit, not the blocks).

**Recommendation: S = 60 mm (rails 6 cm apart) on one 100 mm flat bar, block spacing Lb = 160 mm (set by the base-frame lugs, section 9); if the bar grows to two beams, S up to 120 mm. The user's other agent's suggestion ("several cm apart") is consistent with this, but the reason is stiffness and play, not overturning strength: at S = 40-160 mm the block safety factor never drops below 27 (23 for a single-rail 30 mm stand-in).** (The carriage plates are drawn for S = 60 mm and Lb = 160 mm, section 9; the block loads above were computed with Lb = 120 mm, which is conservative for the pitch moment.)

### 4.3 Beam, joints and supports

- **Backing:** MGN rails need a flat, stiff seat; they follow it. Use 100 x 10 mm 6061 flat bar in 1 m lengths (tapped M3, 10 mm deep, pitch 40 mm; rail screws are M3 x 12) bolted to a 4080 T-slot beam (lying with the 80 mm side down, 40 mm up) every 200 mm with M8 T-nuts.
- **Joining beyond 1.5 m:** the bars and the beams are cut in 1-1.5 m pieces anyway. Stagger the joints: bar joints, rail joints and beam joints at different positions (at least 300 mm apart), each rail joint made on a continuous bar (never over a bar joint), ends cut square, step at the rail joint under 0.05 mm checked with a straight edge and shim, gap under 0.1 mm, blocks passed over the joint before final tightening. A 20 mm x 100 mm aluminium splice plate on the beam underside at each beam joint with four M8 bolts. This is standard practice but unverified here: **the first physical test is to run a block over each joint with an indicator.**
- **Supports (levelling and anchoring), as built for the folding tables (section 3b):** eight cross-bars of 100 x 10 mm flat bar, 762 mm long (the full table depth), every 540-660 mm along the beam (never across the table joint), each with two M8 T-bolts up into the beam's bottom T-slot and four M8 levelling feet (jack screws, rubber pads on the table top) near its corners; one 4 in C-clamp at each end of each cross-bar grips the table's long edge. The feet let the beam stay straight over an uneven table, a step between two tables, or a floor that is not level: the beam bridges, the feet absorb the unevenness, the beam is levelled once with a long straightedge and a level. Boards stay wherever they are; section 7 handles the board-to-rail offset. (For a table that can be drilled, a 200 mm foot plate with M6 through-bolts was the earlier design; the cross-bar couple below is better on a plastic table.)
- **Beam deflection:** supports every 500 mm. The beam needs a second moment of area of about 3.3e5 mm4 for 0.02 mm deflection at mid-span under 100 N (E = 69 GPa); a 4080 T-slot profile is of that order but **the seller's section data must be checked** (Amazon listings do not give Ix). The deflection is calibrated away per stop; it is a straightness budget, not a safety item.

### 4.4 Anchoring to the table, loads per fastener

> **Superseded for the folding-table build by section 3b**: the 200 mm foot plate with through-bolts below was the first design; the recommended mount is the 762 mm cross-bar clamped at both table edges (couple lever 0.70 m, under 2 kgf per clamp). The table-tip rows still apply, with the table masses and leg span of section 3b.

`simul_rail_calc.py anchor`: the roll moment about the rail axis is reacted by a couple of fasteners at the two foot plates flanking the carriage (worst case: carriage midway, two supports share), including the 90 mm lever of the horizontal stall force:

| case (long arm) | base moment incl. lever (N.m) | per-fastener uplift at foot width 80 / 120 / 200 mm (N) | clamp preload for SF 2 at 200 mm (kgf) | table-tip safety factor, table 15 / 25 / 40 kg, 0.75 m deep, rail 150 mm from the near edge |
|---|---|---|---|---|
| working set blocked | 13.6 | 85 / 57 / 34 | 6.9 | 3.2 / 5.4 / 8.6 |
| arm swing | 16.3 | 102 / 68 / 41 | 8.3 | 3.2 / 5.3 / 8.5 |
| envelope blocked (any height, fault) | 33.6 | 210 / 140 / 84 | 17.2 | 1.4 / 2.3 / 3.7 |

Compared with today's mount of the long base (docs/ANTI_TIP.md: two C-clamps on the rear ears, 34 kgf per clamp for the working set at SF 1.5, 86-93 kgf for the envelope), **the rail anchor needs about 5 times less force per fastener, because the foot plate is 200 mm wide against the base's 102 mm ear spacing and 4 or more fasteners share the load.** The user's statement that the C-clamp holds the regular SO-101 well fits: the stock arm's envelope is 16.3 N.m, the long arm's 29.2 N.m. Options, in order of preference: (1) 2 C-clamps per foot plate on the table edge (the user already has clamps), at least 8 kgf each; (2) M6 through-bolts with fender washers or a backing plate under a table top of at least 18 mm ply/MDF (needs the user's permission to drill; pull-through of M6 with a 30 mm washer in 18 mm ply is in the kN range, assumption not tested); (3) weigh the table down. **The table itself tips only if it is light: under about 25 kg the envelope fault case falls below SF 2** (table row). Software rule to keep: TCP at most 250 mm above the base plane outside transit (the working set), as in ANTI_TIP.md.

## 5. Drive, control, power, cables

- **Drive: GT2 6 mm belt, both ends anchored to the beam, NEMA17 and 20-tooth pulley on the carriage** (the belt runs through the pulley and an idler on the carriage, 1:1, no loop). Steps per mm: 200 steps x 16 microsteps / (20 teeth x 2 mm) = **80 steps/mm**. Stiffness: with the belt anchored at both ends the two sections act in parallel, k = EA(1/a + 1/b), minimum 4 EA / L at mid-stroke; **assuming EA = 25 kN for a 6 mm GT2 belt (ASSUMPTION, not from a datasheet)** k is about 24 N/mm at L = 4.15 m and 50 N/mm at 2.0 m, so a 12 N arm-swing reaction moves the carriage 0.5 mm and the 50 N stall about 2 mm. Acceptable for a calibrated stop (the 5.5 mm and 30 mm clearances dwarf it) and gives a clean measure of the belt-stretch test; if it is not, add the optional detent pin or rail brake. A 0.5 m/s speed and 1 m/s2 acceleration need under 4 N of drive force for a 4 kg carriage: a NEMA17 (59 N.cm holding, 2 A, 17HS19-2004S1) delivers about 90 N at the 20T pulley, far more than needed. Steppers hold their position unpowered only weakly, so the driver stays energised while the arm works.
- **Controller:** BTT SKR Mini E3 V3.0 (STM32G0, integrated TMC2209 drivers over UART, 12/24 V, USB micro-B, X-min and X-max inputs). Firmware: Marlin with `G28 X`, `G1 X<mm> F<mm/min>`, `M114` position report, all over USB serial (115200). Marlin's software end stops and the two endstops give the limits. Alternative: Klipper on the same board (needs a host). TMC2209 stallguard is not used for homing (a belt carriage is not a reliable stall target); mechanical endstops are.
- **Homing and safety:** two KW12-3 roller microswitches (normally-closed wiring so a cut wire reads as a trigger), one at each end, flags on the carriage (`endstop_flag.stl`); rubber bump stops 10 mm beyond the switches; software limits 20 mm inside the switches. Home to X-min, back off 5 mm, re-home slowly, then measure the full stroke to X-max once to check the belt scale (section 7). The arm's e-stop (Space) stays as is; the drive adds its own: driver disable on USB loss (Marlin `M0`), supply switch on the beam.
- **Drag chain:** 15 x 30 mm semi-enclosed chain (R28 bend radius), length about stroke/2 + 0.4 m (about 1.2 m for the 2 m rail, 2.3 m for 4.15 m), carried in an aluminium channel on the table for chains over 1 m; the chain carries: the arm's USB (servo bus), the wrist camera cable, the arm's 12 V supply and the stepper cable. **Open issue:** an optical USB 3 cable (needed because a passive USB 3 cable is limited to about 3 m, and the wrist camera is a global-shutter USB camera) has a minimum bend radius that may not tolerate a drag chain; an active-copper USB 3 repeater cable or a small host mounted on the carriage with only Ethernet and power in the chain is the fallback (section 11). Not tested.
- **Power:** one 24 V 10 A supply for the stepper and controller (about 50 W peak), the arm's existing 12 V supply on its own cable through the chain; a common ground at the carriage; 5 A fuse on each branch. Keep the stepper wiring away from the wrist-camera cable, and shield it.

## 6. Tipping and loads (MuJoCo)

**Model.** `simul_loads.py`: MuJoCo inverse dynamics with the repo's `stability_whole.Arm` (the same model and sign conventions as the anti-tip study of PR #121), wrench of the arm on its base about the pan axis. 100 g payload (ASSUMPTION: the heaviest weighted FIDE king; the sim piece sets carry 5-14 g, the anti-tip study used 60 g; the payload moves the moment by under 1 N.m). Grid of poses 5 x 5 x 5 x 4 over the joint limits (coarse; the extremes are on it). Cases: static; arm swings (every sign corner of the planner's joint acceleration limits, 40/30/40/60 rad/s2, at zero velocity, and of the velocity limits at zero acceleration); carriage acceleration 0.5, 1, 2, and 5 m/s2 (the e-stop) along the rail and across it added to the static pose with the arm's mass at its centre of mass; blocked TCP at servo stall (cap 50 N) and human push (30 N). "Working set" = TCP at most 250 mm above the base plane; "envelope" = anywhere. Link masses: the long arm uses the PLA kit masses (`STRUCT_PLA_MASSES=1`, 0.785 kg arm + payload); the stock and extended rows use the generated model masses (0.585 kg and 0.635 kg; a first run that applied the long-arm PLA masses to all three gave values 3-5 % higher, kept in `loads_stock.json`, `loads_extended.json`; the stock/extended carriage-acceleration and human-push-working-set entries come from that first run; the reruns are `loads_stock_nopla.json`, `loads_extended_nopla.json`).

**Base moment about horizontal axes, Mh (N.m); horizontal force Fh (N):**

| case | stock | extended | long |
|---|---|---|---|
| static, any pose (heaviest piece, full reach) | 1.4 | 1.8 | 2.9 |
| arm swing, working set | 8.2 | 9.9 | 15.2 |
| blocked TCP at stall, working set (TCP <= 250 mm high) | 8.5 | 7.0 | 9.1 |
| blocked TCP at stall, envelope | 16.3 | 25.6 | 29.2 |
| human 30 N push, working set / envelope | 6.0 / 12.4 | 5.5 / 15.9 | 5.9 / 21.9 |
| carriage 5 m/s2 emergency stop on top of static | 2.0 | 2.3 | 3.2 |
| carriage 1 m/s2 on top of static | 1.7 | 2.1 | 2.9 |
| largest horizontal force (stall cap 50 N) | 50 | 50 | 50 |

(`docs/simul_rail/loads_*.json`. Long arm: tip reach 703 mm at the joint limits, centre of mass up to 398 mm above the pan axis.) The long arm's envelope 29.2 N.m and working set 9.1 N.m match the anti-tip study's 29.2 and 9.1 N.m, so the pipeline reproduces the published numbers.

**Findings.**
1. **Carriage acceleration is negligible**: even the 5 m/s2 emergency stop adds 0.25-0.4 N.m (the moving mass is under 1 kg of arm; the rest is the carriage plate, which sits on the blocks), and at 1 m/s2 under 0.1 N.m. A 1 m/s2 profile never matters for tipping. The drive force is under 4 N.
2. **What dominates is the arm itself**: swings of 8-15 N.m and a blocked TCP of 9-29 N.m. These are the same demands the C-clamp mount of the anti-tip study handles today; the rail moves them from "two ear clamps 102 mm apart" to "foot plates 200 mm wide".
3. **No tipping of the carriage on its rail**: every block is retained both ways; block loads are 76-379 N against 9,110 N (section 4.2, safety factor 27 at S = 40 mm, above 40 at S >= 120 mm).
4. **The anchor is what can fail**: section 4.4. At SF 2 the working set needs 7-8 kgf per fastener, the envelope fault 17 kgf, against 34 and 86-93 kgf per clamp for today's long-base C-clamps. The table must be at least about 25 kg, or fixed, for the fault case.
5. **Stock arm on a rail**: the stock arm's loads are the smallest (16 N.m envelope), so a stock arm would be fine mechanically, but it cannot reach FIDE boards (section 2); not studied further. Extended: 25.6 N.m envelope, 7.0 working set, same conclusion.

**Compared with today's C-clamp.** The user says the C-clamp holds the regular SO-101 well; stock envelope 16.3 N.m on the clamp mount is within what the existing clamp study covers for the long arm (29.2). On the rail, clamps at the foot plates (200 mm apart) need about 5 times less force for the same moment than the base-ear clamps (102 mm apart), so the C-clamps the user already has are enough, applied to the beam feet rather than to the base.

### 6b. Dynamic run: the carriage hopping between boards (`simul_hop.py`, `docs/simul_rail/hop.json`)

Long arm, 100 g piece, MuJoCo forward dynamics. The carriage is a 3 kg mass (ASSUMED) on the belt (spring 24 N/mm, i.e. the 4 EA / L minimum of the 4.15 m belt with the ASSUMED EA = 25 kN; damping ratio 0.3; motor force capped at 60 N) following a trapezoid reference; the arm runs in the carriage frame under pseudo-gravity g - a(t), the carriage acceleration is closed on the arm's reaction force, so belt springiness, lag and the arm's reaction are in. Servos: PD (Kp 20 N.m/rad, Kd 1 N.m.s/rad, ASSUMED) around the held pose plus the hold torque as feed-forward, clipped at the 2.94 N.m stall; the wrist roll and the jaw are held by a soft PD. Hop 0.52 m (one board pitch) at 0.5 / 1 / 2 m/s2, vmax 0.5 m/s, and an emergency stop at 5 m/s2 from 0.5 m/s. Arm poses: parked (the anti-tip rest pose), carry (TCP about 0.3 m out and 0.12 m up), farthest holdable reach (0.73 m, 1.76 N.m worst servo); pan 0 (arm along the rail) and 90 degrees (across it).

| case (peak values) | TCP world acceleration (m/s2) | TCP deflection vs the carriage (mm) | carriage lag (mm) | base moment (N.m) / force (N) | worst servo torque (N.m) | belt force (N) |
|---|---|---|---|---|---|---|
| parked, hop 1 m/s2 | 1.2 | 1.2 | 1.1 | 0.8 / 1.0 | 0.26 | 5 |
| parked, hop 2 m/s2 | 2.3 | 2.4 | 1.3 | 0.9 / 2.0 | 0.27 | 11 |
| parked, e-stop 5 m/s2 | 5.7 | 5.0 | 1.6 | 0.8 / 5.0 | 0.48 | 27 |
| carry, hop 1 m/s2 (pan 0 / 90) | 1.2 / 1.2 | 1.6 / 1.5 | 1.1 | 1.0 / 0.9 | 0.85 / 0.73 | 5 |
| carry, hop 2 m/s2 (pan 0 / 90) | 2.3 / 2.4 | 3.2 / 3.0 | 1.3 | 1.1 / 0.9 | 0.97 / 0.73 | 10 |
| carry, e-stop 5 m/s2 (pan 0 / 90) | 5.7 / 5.9 | 6.2 / 6.5 | 1.6 | 1.4 / 1.1 | 0.86 / 0.73 | 26 |
| far reach, hop 1 m/s2, along the rail (pan 0) | 1.5 | 0.4 | 1.1 | 3.0 / 1.1 | 1.76 | 5 |
| far reach, hop 1 m/s2, ACROSS the rail (pan 90) | 1.7 | **16.7** | 1.1 | 3.0 / 1.1 | 1.75 | 5 |
| far reach, hop 2 m/s2, across the rail | 3.5 | **32** | 1.2 | 3.0 / 2.1 | 1.75 | 10 |
| far reach, e-stop 5 m/s2, across the rail | 5.0 | **38** | 1.6 | 3.0 / 3.4 | 1.75 | 24 |

Findings. (1) No servo saturates in any case (worst 1.99 N.m of 2.94) and the base moment during hops is 0.8-3.5 N.m, an order of magnitude below the stall cases of section 6: **carrying a piece through a hop is mechanically benign for the arm and the rail.** (2) The piece sees at most 7 m/s2 at the TCP in the worst e-stop (and 1.2-2.4 m/s2 in a normal hop); the project's grip study found normal grasps holding from about 40 m/s2 at mu 0.3 (quoted from the team's notes, not re-verified here), so **the piece stays in the gripper with a safety factor of at least 5 in an e-stop and 15-30 in a hop**. (3) The belt model leaves no residual vibration (settles inside the 1.8 s window; carriage lag at most 1.7 mm, belt force at most 27 N, inside the 60 N cap). (4) **The arm must not be extended across the rail during a hop**: at full reach and pan 90 degrees the servo compliance alone shifts the TCP by 17 mm at 1 m/s2 (32-38 mm at 2 m/s2 or an e-stop), which would hit the neighbours; a compact carry pose (0.3 m reach) deflects 1.5-3 mm. Rule for the scheduler: before any carriage move retract to the carry or parked pose, acceleration at most 1 m/s2 with a piece in hand. (5) The deflections scale with 1/Kp of the real servo, which is unknown (ASSUMED Kp 20 N.m/rad); the first real run should measure it. The carriage moves between boards with the arm parked cost nothing: 0.8 N.m, 0.26 N.m servo torque, TCP moving 1.2-5 mm.

### 6c. Power-off fall on the carriage (`ik_chess/scripts/simul_fall.py`, `docs/simul_rail/fall.json`)

Built on the #113 power-off tool (`ik_chess/restpose.py`): the full IK scene (board, real-size pieces, trays, table), long arm with the base 60 mm above the table (the carriage stack), actuators off, shoulder spring on, lift hard stop at -60 degrees, joint friction 0 and the model's. Logged: every arm-vs-scene contact (first contact, arm body and object, approach speed along the contact normal, normal impulse), and the wrench of the arm on its base. Peak contact force is solver dependent (soft contacts); the impulse is the robust number.

| pose (pan 0, towards the board) | what hits what | approach speed | impulse (N.s) | base wrench (N.m, N) |
|---|---|---|---|---|
| farthest holdable reach (0.73 m, TCP at most 0.15 m up), friction 0 / model | **forearm onto pieces first (0.4 s)**, then the gripper onto the board and, at friction 0, the table | 0.22-0.24 m/s | forearm -> piece 0.16-0.21, gripper -> board 0.13-0.20, gripper -> table 0.04; peak force 2.6-3.8 N | before contact 2.2 / 0.1; after contact 2.0 / 3.5 |
| highest holdable pose (arm about vertical), friction 0 / model | falls back to the lift hard stop; **no contact with the scene in 2.5 s** (the carriage, beam and chain are not in the scene) | - | - | **12.5 / 11 (friction 0), 18.9 / 18.5 (model friction)** |
| carry pose (TCP 0.3 m out) | gripper onto the board at friction 0 only (2.1 s), 0.01 m/s | 0.01 m/s | 0.13 | 1.1 / 2.6 |
| rest pose | none | - | - | 0.9 / 1.6 |

Reading. (1) **Fall from far reach:** the fall is short (the arm starts about 0.1 m up), the impact is gentle (0.2 m/s, impulses 0.1-0.2 N.s, forces under 4 N) and the base sees 2.2 N.m, far below the working-set stall case, so nothing breaks; **but a fallen forearm knocks pieces over** (an impulse of 0.2 N.s on a 10 g piece is a throw), so a power loss with the arm over a board costs that board's position, as it does today. (2) **Fall from an upright arm** is the largest base load: **12.5-18.9 N.m** at the base before any contact (the model's friction makes the arm swing harder against the stop), comparable to the working-set stall 9.1 N.m and below the 29 N.m envelope; with the 90 mm lever it is about 20 N.m on the rail, about 10 kgf per fastener at SF 2 (200 mm foot width), inside the anchoring of section 4.4. (3) **Not modelled and open:** this scene has no carriage plate, rail beam, drag chain or foot plates, so what the arm hits when it swings back over the base is NOT known (the upright case falls backwards 55 degrees to the hard stop and may meet the carriage); the lift hard stop at -60 degrees takes the shock in the model (a rigid stop, impulse not reported). A power-cut rule that avoids the problem: park the arm in the rest pose (0.9 N.m, no contact) before dropping torque, as the project already does for the single-base case.

### 6d. Real shoulder-pan range, and what it does to the two-row layout

The team's calibration for the nov21 stock follower (`calib/lerobot/robots/so_follower/New.json`, id `New`: pan raw range 741-3412 ticks of 4096, mid-range at 2076.5) converted to the model frame by the repo's own `real/driver.Units` (the same path that gives the planner its joint limits; `joint_residual_deg.json` does not touch the pan) gives **-114.9 to +119.9 degrees (span 234.8 degrees)**, against the model's +-110. So the real pan is slightly wider than the model; the long follower's own calibration file is not in the repo, and the same servo and the same mechanical stops are ASSUMED. `ik_chess/scripts/pan_check.py` repeats the point IK (long arm, base 60 mm up, fide_c02, six piece types, tilt at most 15 degrees) for one 57 mm board served from stops that each cover k files, base turned 90 degrees to the rail (boards at pan about +-90, balanced inside the range), pan limits = the calibrated range minus the 2.5 degree planner margin (-112.4 to +117.4):

| files per stop | stops per board | IK cells failing (of 1,536) |
|---|---|---|
| 1 | 8 | 0 |
| 2 | **4** | **0** |
| 3 | 3 | 24 (at pan 116.4 degrees: about 1 degree beyond what the IK accepts) |
| 4 | 2 | 72 |

**So the two-row layout is feasible on the real pan range with 4 stops per board (16 stops for 4 boards)**, which also means the carriage moves between the pick and the place square when they are more than 2 files apart (covered by 6b: benign with the arm in a carry pose). With the model's +-110 range (+-107.5 after the margin) it would also work with 2 files per stop (pan at most about 103 degrees), and 3 files per stop would not. The long follower's actual calibrated range must be read before building (open problem 2).

## 7. Calibration

1. **Steps per mm and travel.** 80 steps/mm computed (section 5). Home to the X-min switch, then command the carriage to the X-max switch and read the stroke back: stroke error gives a scale factor (belt creep and pulley tolerance); apply it in Marlin (`M92 X`). Repeat after the belt is tensioned and after 20 cycles.
2. **Rail axis in the robot frame.** Put a fixed fiducial (the existing ChArUco/board calibration target) on the table within reach of the end stops. Drive to 5-8 stops, at each stop the wrist camera (hand-eye `calib/wrist_hand_eye.json`) measures the fiducial pose in the base frame; a line fit over the stops gives the rail direction (yaw and pitch relative to the base) and per-stop position; the residual gives the rail straightness (beam sag) and a first estimate of the carriage tilt along the rail. The result is a table `stop -> (x, y, z, rpy)` of the base frame in the rail frame, stored with the other calibration files.
3. **Per-board pose and surface at each stop.** The rail only provides a coarse position (the belt gives about 0.5 mm of repeatability, and tables and boards are placed by hand). At every visit the wrist camera scans the board (the project's "walk up to a board" scan, `t_boardscan.py` and the board pose estimate) and returns the rigid board pose in the base frame at that stop. A separate agent builds `BoardSurface` (`ik_chess/ik_chess/surface.py` on branch `board-surface`, `docs/BOARD_SURFACE.md`): board pose plus a residual height field, with `fit_surface`, per-square height, normal and tilt, and its note names this plan: **one surface per rail stop, fitted by the same `fit_surface` in that stop's frame**. I use that interface and invent nothing here: per stop a `BoardSurface` JSON is stored next to the board model JSON (`notes["surface"]`). Because the pose is measured in the base frame at the stop, **the rail plane being different from the board plane is simply part of that pose** (plane tilt through the existing `scene_tilt` mechanism, residual through the surface). Tables offset by a step change the board height and the reach margin by about 5 mm per 10 mm (section 2); a table gap under a board is not allowed to carry a board (boards sit on one table).
4. **Absolute check after install.** The first rail run uses the "touch" check of the nov21 rig: send the TCP over one square at each of the 8 stops and compare with the camera.
5. **When to redo:** after moving the rail, tightening the belt, or any bump; the per-board pose is redone at every visit (section 8), the rail axis and scale only when a stop's measured position drifts by more than 1.5 mm from the table.

## 8. Sensing, planning and game flow

- **Sensing.** The two fixed rig cameras cannot cover eight boards, so the wrist camera is the sensor at each stop: look, locate board (pose and surface), classify the pieces, diff against the expected position. This is the project's "walk up to any board" perception goal; the classifier has to hold at 99 % per board under whatever the room's light is at that stop (open problem: the perception agents' work, not mine). Seven stops of the carriage per round need a look of about 10 s each (assumption).
- **Planner (stage 1, no planner change).** One stop per board means each board is the existing single-robot layout with its own base pose: `Layout.robots[k] = (x_stop, y_rail, yaw)` and the board centre from the per-stop pose. The multi-robot machinery already supports a base pose per robot. The simul scheduler builds the layout for the board it is visiting; the rail is a discrete choice between moves.
- **Planner (stage 2, two-row layout).** Add a prismatic joint to the base: a `slide` joint along the rail axis on the base body in the MuJoCo model (with a position servo actuator whose gains are the belt stiffness above), and a sixth coordinate in the IK twin; the planner then picks the rail coordinate per target square (the dx = 0 choice minimises radial distance; for the base turned 90 degrees it keeps the pan angle inside range). Needs the carriage in the collision model (plate and drag chain) and a planner gate for the carry phase (carriage acceleration limit while holding a piece). Not implemented.
- **Simul scheduler.** Round robin over the boards that need a move. At each arrival: (1) move the carriage to the stop and wait for settle (under 1 s), (2) scan, (3) diff the recognised position against the board's stored position; one legal move expected, anything else flags the board for a re-look and then a human prompt (the classifier has no legality prior; the arbiter on the diff does), (4) the engine moves, (5) execute, (6) rescan to verify, (7) next board. Boards where the human has not moved yet are skipped and revisited. Order: a serpentine sweep saves the long return hop (7 s) but gives the end board two moves in a row; for the one-row layout the return hop is cheap (19 s per round in total), so use the plain loop.
- **Clocks.** A simul is normally untimed on the robot's side; the humans' clocks are theirs. The existing `Clock` class and the "press the clock" skill are per board and optional; I propose **no clock handling by the robot in a simul**. Open question for the user: do they want clocks at all.
- **Recovery.** Carriage lost steps or a bump: re-home at the next stop change (the end switch costs 20-40 s), re-measure the rail axis table entry for that stop. Human nudges a board: the per-visit pose scan absorbs it. Piece dropped: the existing "paused" state, announced; rail motion is inhibited while paused. USB loss: the driver stops on timeout. Opponent move not recognised: the board is skipped and a human is asked.

## 9. Printed and fabricated parts

All printed parts are PLA, are modelled in the repo's usual flow (trimesh, shapely and manifold3d scripts, STL out, bed check; `hardware/simul_rail/tools/build_rail_parts.py`), and fit both beds (X1C 256 x 256 mm, MK3S+ 250 x 210 mm); all are watertight (`hardware/simul_rail/parts_check.json`, picture `hardware/simul_rail/drawings/rail_parts.png`, looked at).

| part | size (mm) | fits X1C / MK3S+ | note |
|---|---|---|---|
| `motor_mount.stl` | 80 x 46 x 6 | yes / yes | NEMA17 pilot and 31 mm pattern, two tension slots |
| `belt_clamp.stl` (x2) | 30 x 14 x 8 | yes / yes | GT2 6 mm tooth-side pocket, M3 |
| `idler_bracket.stl` (x2) | 30 x 24 x 20 | yes / yes | 20T idler, M5 shaft |
| `endstop_flag.stl` (x2) | 40 x 20 x 24 | yes / yes | KW12-3 seat plus flag |
| `carriage_plate_across.stl` (one row), `carriage_plate_along.stl` (two rows) | 300 x 190 x 6 and 300 x 160 x 6 | no (not printed) | references for the 6 mm aluminium plates, S = 60, Lb = 160: four MGN15H 25 x 25 mm M3 patterns at (+-Lb/2, +-S/2) and the four M5 lugs of the base capture frame (`base_frame_spec.json`: (+-35, -71.2) and (+-40, +30.8) mm from the pan axis). `across`: arm faces across the rails (one-row layout); `along`: arm faces along the rail with the pan axis moved 48 mm along the rail (two-row layout). Lug heads clear every block footprint by 5.4 mm (across) and 4.6 mm (along); with the pan axis at the plate centre the along orientation puts a lug under a block (-1.0 mm), hence the offset |

The carriage reuses the long arm's existing printed base capture frame, with its provisional status (`docs/ANTI_TIP.md`, T11, #138). The 4-5 mm head clearances are small but real (washer radius 5.25 mm assumed); drilling by hand needs a jig, which I have not made. The carriage plate (300 x 190 x 6 mm for the one-row build) and the eight 762 mm cross-bars are cut from 6061 plate and flat bar and need a hacksaw or a bandsaw and a drill; no part of this needs a CNC. Bom items without an Amazon link are marked below.

## 10. Assumptions (all of them)

- Table: unknown. Used: 0.75 m deep, 15-40 kg, rail 150 mm from the near edge, 18 mm ply top; one row needs 4.3 m of table length, two rows 1.4 m of depth.
- FIDE board: border 25 mm, board top 20 mm, no hinge gap, 30 mm clear between boards; pieces at real size (95 mm king; tallest 112 mm).
- Reach: point IK, tilt at most 15 degrees, wrist at least 3 degrees inside the stop, minimum 75 mm from the pan axis to the playing edge; model joint range for shoulder pan +-110 degrees (the real calibrated range is not checked).
- Heaviest piece 100 g; carriage plate and fittings 3 kg; pan axis 90 mm above the block plane.
- Belt: EA = 25 kN (no datasheet); belt creep and rail play not measured; MGN15 kits are the ZF class (4-10 um).
- Move time 80 s per move (today's real speed); look time 10 s; carriage 0.5 m/s, 1 m/s2.
- Anchor: through-bolt pull-through and clamp friction are not tested; the 17 kgf and 8 kgf figures are the demand, not a test.
- Base capture frame hold-down remains provisional (ANTI_TIP.md, T11).

## 11. Open problems and next steps

1. **Planner check on the rail layouts** (collision with neighbours, the plate, the drag chain, the table edge): reach is done, clearance is not. Run `matrix_check.py --planner` style checks at the chosen gap for the long arm on `fide_c02`.
2. **Two-row layout:** the nov21 follower's calibrated pan range (-114.9 to +119.9 degrees) makes it feasible with 4 stops per board (section 6d); the long follower's own calibration is not in the repo and must be read (and confirmed to match) before building.
3. **Optical USB in a drag chain** is untested (bend radius); decide cable vs carriage host.
4. **Belt stiffness and rail play** are assumed; a 20 cm test rig with the real parts would measure both before 8 boards are committed to.
5. **Done (6b, 6c) with the limits stated there:** the dynamic hop with a piece and the power-off falls are run. Still open: the fall scene has no carriage plate, beam, chain or foot plates (what the arm hits when it falls backwards over the base is unknown); the servo stiffness (Kp 20 N.m/rad) and belt stiffness are assumed.
6. **Per-stop BoardSurface estimation accuracy** is the board-surface agent's open item (its section 3 is a plan).
7. **Perception per stop** under 8 different lights (separate workstream).
8. **Table dimensions** from the user decide the layout and the anchor.

## 12. BOM (Amazon, US) for the recommended build: one row of 8 on two folding tables

**Verification status.** Amazon returns HTTP 503 to page fetches here, so no price could be read. What was verified on 2026-11-22/23: each URL below appeared in Amazon (or retailer) search results with the quoted title (listing title and ASIN seen). URLs are plain `/dp/ASIN`, no affiliate tag. Seller descriptions are the sellers' claims. **The "est. USD" column is MY GUESS at current prices, not a checked price**; it exists so the total can be added up. Items without a link were not searched.

| # | item | title as listed | ASIN / URL | qty | est. USD (guess) | notes / flags |
|---|---|---|---|---|---|---|
| 1 | MGN15 rail 1500 mm + 1 MGN15H block, kit | "SUOFEILAIMU 15mm Linear Guide MGN15 1500mm Linear Rail Way + MGN15H Long Linear Carriage..." | B09KRJP69G, https://www.amazon.com/SUOFEILAIMU-Linear-1500mm-MGN15H-Carriage/dp/B09KRJP69G | 6 | 420 | 2 lines x 3 pieces = 4.5 m each; 6 blocks (4 used, 2 spare); unbranded; listing weight looks wrong; alt B09P4L9TW6 https://www.amazon.com/JUN-STORE-Linear-1500mm-Carriage-SENMIAO-TH/dp/B09P4L9TW6 |
| 2 | 4080 T-slot, 1500 mm | "4080 Aluminum Extrusion T Slot with 1 Closed Faced Side 1500mm ... (Kwweeoo)" | B0CSG9CHKF, https://www.amazon.com/Aluminum-Extrusion-Extruded-European-Kwweeoo/dp/B0CSG9CHKF | 3 | 105 | 6063-T5 per listing; slot width and section data (Ix) not stated: check |
| 3 | 6061 flat bar 10 x 100 x 1000 mm | "Mssoomm Aluminum Flat Bar 10mm x 100mm x 1000mm, 99.6% Al, Straight Edge" | B08Y69SWV6, https://www.amazon.com/clp/B08Y69SWV6 | 13 | 455 | 5 as rail seat (beam top, joints staggered), 8 cut to 762 mm as cross-bars (the off-cuts are spare); "99.6 % Al" is not 6061: ask the seller; 80 mm width not found; tap M3 10 mm deep on the 5 seat bars; this is the biggest cost: a 4040 profile or angle cross-bar may be cheaper |
| 4 | M8 T-nut + bolt hardware kit | "BLCCLOY 120Pcs 4040 Aluminum Extrusion Hardware Kit - M8 T Slot Nuts & Bolts..." | B0FPFKV5M4, https://www.amazon.com/BLCCLOY-120Pcs-Aluminum-Extrusion-Hardware/dp/B0FPFKV5M4 | 1 | 20 | 60 T-nuts: 16 for the cross-bars, 25 for the seat bars, spare |
| 5 | M8 levelling feet, 8 pack | "8pcs M8 Adjustable Rubber Furniture Levelers Screw in Threaded Furniture Legs Leveling Feet..." | B0BKF4V2KF, https://www.amazon.com/Adjustable-Furniture-Adjustable-M8-Protector/dp/B0BKF4V2KF | 4 packs (32 feet) | 40 | 4 per cross-bar; tap M8 in the 10 mm bar; load ratings in listings vary 10x |
| 6 | **4 in C-clamp, 2 pack** | "4 Inch C-Clamp Set, Heavy Duty Steel C Clamp ... (2PCS)" | B09M7DJR3H, https://www.amazon.com/C-Clamp-Industrial-Strength-Woodworking-Building/dp/B09M7DJR3H | 7 packs (14; the user's 2 owned clamps make 16) | 126 | 4 in jaw opening, 2 in throat per listing; alt B098QFWS3D (CEE 2-pack, 2-1/4 in throat) https://www.amazon.com/CEE-Woodworking-Industrial-Strength-Household/dp/B098QFWS3D ; the user's own clamps must open >= 65 mm (lip 38 + bar 10 + pad) |
| 7 | 6061 plate 1/4 in, 12 x 12 in | "1/4" x 12" x 12" Aluminum Plate, 6061 Aluminum" | B08Z8DYVWL, https://www.amazon.com/12-Aluminum-Plate-6061/dp/B08Z8DYVWL | 1 | 30 | carriage plate 300 x 190 mm (fits 305 x 305); cut and drill by hand |
| 8 | NEMA17 stepper 59 N.cm 2 A | "DOLUNTO 3PCS Nema17 Stepper Motor 48mm 17HS19-2004S1 Motor 59Ncm..." | B0B76CKYW2, https://www.amazon.com/DOLUNTO-Nema17-Stepper-17HS19-2004S1-Printer/dp/B0B76CKYW2 | 1 pack of 3 | 25 | specs are seller claims |
| 9 | controller with TMC2209 | "BIGTREETECH SKR Mini E3 V3.0 32 Bit Control Board Integrated TMC2209 UART Stepper Driver Supports Marlin/Klipper..." | B0DFH6HDJ4, https://www.amazon.com/BIGTREETECH-Integrated-Supports-Compatible-Motherboard/dp/B0DFH6HDJ4 | 1 | 35 | one result says V2.0 in its body: check the revision |
| 10 | GT2 20T drive pulley, 5 mm bore | "10pcs 20 Teeth 2GT Timing Pulley 20T, Bore=5mm, for Width=6mm 2GT Timing Belt..." | B0G49YW1V3, https://www.amazon.com/Timing-Pulley-20Teeth-Accurate-Diameter/dp/B0G49YW1V3 | 1 pack | 10 | |
| 11 | GT2 20T idlers | "Onyehn 10Pcs GT2 Idler Timing Pulley 20T 5mm Bore for 6mm Belt 3D Printer" | B07J4JC2N7, https://www.amazon.com/Onyehn-Timing-Bearing-Suitable-Printer/dp/B07J4JC2N7 | 1 pack | 10 | |
| 12 | GT2 6 mm belt, 5 m kit | "1Set Aluminium GT2 20T Idler with 5M 2GT Timing Belt 6MM Kit 20 Tooth Idler Pulley Bore 5mm..." | B0GWSJQR6L, https://www.amazon.com/Aluminium-Idler-Timing-Tooth-Pulley/dp/B0GWSJQR6L | 2 | 30 | the belt needs about 4.7 m plus the path on the carriage: two 5 m kits (joined belts are not allowed: use one belt, keep the second as spare); kit contents unclear |
| 13 | KW12-3 limit switches | "HiLetgo 10pcs Micro Limit Switch KW12-3 AC 250V 5A SPDT 1NO 1NC..." | B07X142VGC, https://www.amazon.com/HiLetgo-KW12-3-Roller-Switch-Normally/dp/B07X142VGC | 1 pack | 8 | |
| 14 | drag chain 15 x 30 mm, 1 m | "uxcell Drag Chain Cable Carrier Open Type with End Connectors 15X30mm 1 Meter Plastic..." | B07M7WNHPF, https://www.amazon.com/uxcell-Carrier-Connectors-Electrical-Machines/dp/B07M7WNHPF | 3 | 36 | another uxcell listing of the same size says it cannot be opened: check "openable" |
| 15 | 24 V 10 A supply | "ALITOVE DC 24V 10A 240W Power Supply Adapter ..." | B078RYWZMH, https://www.amazon.com/ALITOVE-Transformer-Universal-Regulated-Switching/dp/B078RYWZMH | 1 | 25 | mains: fuse and cover |
| 16 | USB 3.0 optical extension, 10 m | "10m Fiber Optical USB 3.0 Extension Cable, Male to Female ... (FIBBR)" | B07BW91RHZ, https://www.amazon.com/FIBBR-Female-Active-Extension-Optical/dp/B07BW91RHZ | 1 | 55 | **open issue: bend radius in a drag chain**; alt 15 m Lindy active B07988PYBP https://www.amazon.com/LINDY-43099-Active-Extension-Cable/dp/B07988PYBP |
| 17 | empty 25 lb sandbag (ballast) | "25 lb Sand Bag (Empty)" | B00PHXNPIY, https://www.amazon.com/25-lb-Sand-Bag-Empty/dp/B00PHXNPIY | 2 | 40 incl. sand (hardware store) | one per table under the centre line; alt woven 12 x 20 in 3 pack B0GPH39NMR https://www.amazon.com/Sandbags-Polypropylene-Protection-Fillable-Control/dp/B0GPH39NMR |
| 18 | rubber pads for leg ends; aluminium angle 40 x 40 x 4.5 m (chain shelf, bracket); M3/M5/M8 screws; cable ties; fuses | not sourced | not sourced | as needed | 115 | hardware store; not searched |
| 19 | PLA printed parts (6) | printed on the X1C or MK3S+ | `hardware/simul_rail/stl/` | 1 set | 3 | belt clamps x2, idler brackets x2, motor mount, end-stop flags x2 |
| 20 | **two 8 ft folding tables** (section 3b) | Lifetime 8 ft commercial folding table 22980 | https://www.homedepot.com/p/Lifetime-8-Foot-White-Granite-Plastic-Folding-Table-Commercial-22980/322437114 | 2 | 300 new (about 90 on Craigslist) | listing snapshots $150-239 each |

**Total (guess): about $1,590 without tables, about $1,890 with two new tables, about $1,680 with two Craigslist tables.** Plausible range $1,500-2,300 given the uncertainty of the guesses. The flat bar (13 pieces, about $455) is the largest line; if the cross-bars are made from cheaper aluminium angle or 4040 profile the total falls by about $200.

## 13. What I need from the user

1. **Approval of the plan** (Start here lists exactly what: layout, tables, BOM, the 6 printed parts, hand-cutting of aluminium, no clocks). Nothing has been bought, printed or cut.
2. **The tables** (the user asked me to find them): recommended two Lifetime 8 ft 22980 new (about $280-480), or two used 8 ft folding tables from Craigslist (the Dublin $50 Lifetime and the Campbell $40 Parker are live today). A table with a different height or a hinged middle is workable but changes the numbers by little.
3. **Their own C-clamps:** jaw opening at least 65 mm (the stock-arm mount uses two clamps the user already owns).
