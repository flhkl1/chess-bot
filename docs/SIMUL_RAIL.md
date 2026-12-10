> **Superseded for the build by docs/SIMUL_BUILD_GUIDE.md (#591, tracked in #593); this doc is history.**

# Simul rail: 8 simultaneous games on FIDE boards (issue #202, PR #203)

> Chess clocks removed 2026-12-05 at the user's request: the robot presses no clock and the sim has none. Mentions of clocks below are historical (kept as the record of earlier results) unless a section says otherwise.

## Start here (2026-11-23)

**DECISION 2026-11-23, about 21:00 (user: "simul: yes"): lean B-wood, wheels bench-tested first.** The plan is the lean B-wood (own wooden table, 2040 V-slot beams, V-wheels, the arm's own servo bus as the drive). **Phase 1 is the wheel bench test (section 3h: kit about $40-65, 30 minutes, household tools); nothing else is bought until it passes.** If it fails, the same beams take MGN15H rails (+$240). Correction found while writing the test: wheels on top need a hold-down (pre-loaded wheels on the inner faces); the kit is 12 wheels. Layout for renders: `hardware/simul_rail/layout_Bwood_lean.json`.

**Status 2026-11-24.** (1) **Gate:** only the user's wheel bench test (3h, issue #229, `needs-user`); if it fails the same beams take MGN15H rails. (2) **Planner (#220, PR #230, not merged):** with the rail axis, per-move stops and a carry hop, `g1f3` passes (the held piece is lifted over the pieces the hop sweeps, wrist leaning); the all-boards B-wood run (`ik_chess/scripts/rail_bwood.py`, 8 boards) is queued and its numbers are not in yet. (3) **Board 1 in the R render:** every move failed because the graveyard-tray placement put the black spare queen on d1 (trays were placed from world x = 0, not from the board centre); it was a scene bug, not a design limit, fixed in PR #241. (4) **Software:** carriage driver #226, sim carriage model #227, wiring #228 (carriage-sw agent). Clocks are not an open item.

**All dollar figures below are my guesses** (Amazon blocks price reads here; only the strut at $35.57 and the table prices are listing snapshots). Per-line estimates are in section 12 and `ik_chess/scripts/simul_rail_cost.py`; nothing is ordered.

| variant | what it is | est. total, Craigslist tables / new tables |
|---|---|---|
| **B-wood LEAN (conditional: V-wheels and the arm's own servo bus)** | the same table and boards, V-slot beams with V-wheels instead of MGN15 rails, **one STS3215 servo on the arm's bus** drives the belt (no NEMA17, SKR board or 24 V supply), a loose cable loop instead of the drag chain; **only if a 30-minute bench test of the wheel carriage passes (10 N.m about the rail axis, tip shift under 0.5 mm, no lift-off)**; if it fails, add MGN15 rails (+$240) | **about $355 including the $99 table** (guess; line items in section 3g) |
| **B-wood (new primary, your wooden table)** | two rows of 4 DIFFERENT boards facing on a table you build from 2x4s and a 4x8 sheet (48 x 96 in); one 4080 beam screwed into the top on the centre line, two MGN15 rails, the arm base along the rail; **plannable only after #220** | **about $700 including the table ($600 without)** with the recommended 15/32 plywood top (table about $99); $682 with OSB, $728 with 3/4 plywood, about $700 with a 2x4 plank top (guesses; the sheets and the $3.72 2x4 are Home Depot listing snapshots) |
| **R, recommended** | one row of 8 on two 8 ft folding tables end to end; 4.8 m beam; twin MGN15 rails; 10 steel-strut cross-bars, 20 C-clamps | **about $1,400 / $1,610** (clocks not counted: you own them) |
| **B, budget (NOT PLANNABLE TODAY, see below)** | two rows of 4 facing on the two tables side by side; about 2 m of rail (half the beam, rails, belt, chain); 5 cross-bars; plywood carriage plate; USB 2.0 repeater instead of the optical cable | **about $920 / $1,130** |
| **B-, budget-lite** | B with ONE rail line and one clamp per cross-bar | **about $720 / $930** (under $800 with Craigslist tables) |

**B status (honest): B cannot be planned with a fixed base; choosing a stop per move fixes the short moves; a carry hop is needed for the long ones; that planner feature does not exist yet (#220).** B is physically reachable: every square is inside the arm's reach and pan range from one of its 4 stops per board (point IK, 0 of 1,536 cells failing). But the existing planner assumes a fixed base (`Skills.pick` and `place` have no rail axis). In B the pan window of a stop is asymmetric: toward the pan zero (the "ahead" side) a stop reaches far, away from it (the "behind" side) only about 25 degrees (about 60 mm at the near rank). So from a stop centred on files e-f, the squares g1, f3, e1 and h1 all plan on one row (`diagB_A2.json`), while on the mirrored row some of them fall on the behind side and fail. The render agent's executed Nf3 on B fails with "IK infeasible for every yaw/tilt" because both stops it tried leave one square behind the window. **Fix (issue #220, test first): a stop chosen per move, continuous along the rail (any square can be served from a stop that faces it), and a carry hop when pick and place cannot share one stop.** Short moves then plan from one stop; a bishop or queen across the board needs the hop (benign for the arm and the piece, section 6b). It is estimated at a few days of planner work. **Until it lands, R is the only variant that runs today**; B and B- need that work first.

**Clocks (you own them).** Not counted in any total. The design clock is the **largest common club clock, the DGT 3000, 166 x 114 x 65 mm**; the layout uses **70 mm board gaps** (so its overhang over the 25 mm border stays out of the playing area; no cost in rail length, 4.5 m rails still cover the 4,166 mm stroke); a smaller clock (DGT 1001, 155 x 60 x 42 mm) fits too. Each clock stands on the strut cross-bar to the board's +rail side, long axis across the table; R: starts 250 mm from the near table edge, buttons 32 mm in from each end (assumed; button height not published, top surface + 5 mm); B: starts 90 mm from the seam. The robot presses its own end after every move from the board's own stop. Positions: `layout_*.json` (`clock_model`, `clocks`). Section 3e has the sizes of the other clocks.

**Will a Lifetime table work? Yes, the commercial 8 ft model is the design table.**

| table | R (one row of 8) | B (two rows of 4) | notes |
|---|---|---|---|
| **Lifetime 8 ft x 30 in commercial, non-folding top (22980 / 2980)** | **2 tables end to end** (4.88 x 0.76 m) | **2 tables side by side** (2.44 x 1.52 m) | rigid flat top, 39.9-41.2 lb each; the design table |
| Lifetime 8 ft **fold-in-half** | 2 end to end | 2 side by side | the centre hinge falls at x = 1,219 mm, which is the gap between boards 2 and 3 of each table (boards are symmetric about the table centre), so no board sits over the hinge; the strut bar standing there is levelled on its feet, which bridges any step or flex at the hinge |
| Lifetime **6 ft** (72 x 30 in) | **3 tables** (5.5 m; 3 + 3 + 2 boards, joints at 1,829 and 3,658 mm, never under a board) | **4 tables** (two per row, 3.66 x 1.52 m; 3 + 1 boards per row) | more joints; the tables are lighter (check), so more ballast for R |
| any other 8 ft x 30 in folding table | same as the commercial model | same | check below |

**Check on whatever table you have:** (1) the **leg-frame span across the width** (the tip numbers assume 0.62 m; measure it) and the weight (R needs one 25 lb sandbag per table if the table is under about 25 kg); (2) **top flatness** with a straightedge (the strut feet absorb steps of a few mm, not a sagging top); (3) **edge lip thickness** about 38 mm for the 4 in C-clamp, and that the lip is continuous where the clamps go; (4) table height (29 in assumed).

**Clock time math (R, 8 boards, today's speed).** Per board visit the robot spends S_b = move 80 s + board read 30 s + rail travel about 3 s = about **113 s**; a round of 8 boards is R = 8 x 113 = **904 s = 15.1 min**. The robot's clock on a board runs from the opponent's button press to the robot's own, so per move it burns **c_r = R - t_o** (t_o = the opponent's think time per move, bounded by R). Robot clock for 40 moves = 40 x (R - t_o):

| case | R | t_o = 1 min | t_o = 5 min | t_o = 10 min |
|---|---|---|---|---|
| 8 boards, today (S_b 113 s) | 15.1 min | 14.1 min per move = 9.4 h | **10.1 min = 6.7 h** | 5.1 min = 3.4 h |
| 4 boards, today | 7.5 min | 6.5 min = 4.3 h | 2.5 min = 1.7 h | 0 (opponent is the bottleneck) |
| 8 boards, arm and read 2x faster (S_b 57 s) | 7.5 min | 6.5 min = 4.3 h | 2.5 min = 1.7 h | - |

So at today's speed a 40-move game costs the robot about **7 hours** of clock with a 5-minute opponent, and the opponent about 3.3 hours: set a **long, asymmetric time control (robot side 7 h or no limit, opponent side e.g. 90+30)** or run the simul untimed on the robot side. **What a 90+30 for the robot too needs:** its budget is (90 min + 40 x 30 s) / 40 = **165 s per move**, so R - t_o <= 165 s, i.e. R <= 165 s + t_o: with a 90 s opponent R <= 255 s, which for 8 boards means **S_b <= 32 s per board** (3.5 x faster than today: for example a move in 20 s, a board read in 9 s, rail 3 s); with t_o = 2 min S_b <= 36 s; for **6 boards S_b <= 43 s, for 4 boards S_b <= 64 s** (1.8 x faster). The levers are the arm's move time (80 s) and the board read (30 s); the rail is already 3 s. The sim plays a move in about 16 s, so the arm hardware speed limit is the real unknown.

**B-wood, in one paragraph (details in section 3f).** You build the table (a 2x4 frame, a **15/32 in plywood top (recommended; OSB $12 or 3/4 in plywood $69 also work; a top of 2x4s laid flat needs 14 boards and is bumpy, so no roll-up boards on it)**, **48 in wide minimum, not 30 in**: two 480 mm boards alone are 38 in, and a 60 mm FIDE board with its border plus the 75 mm arm zone needs 48 in with 25 mm to spare; 52 in is comfortable) and screw a single 4080 beam straight into the top on the centre line. **I recommend two MGN15 rails in the beam (as before) rather than V-wheels**: a V-wheel carriage on table-mounted beams has no hold-down (it rocks above 2 N.m of roll moment; the arm swings give 15 N.m) and a roll stiffness of 360-12,000 N.m/rad against the 7,500 the grasp needs, so its tip would move 3-20 mm per swing at plausible wheel stiffness (0.03-0.2 N/um) against 0.16 mm for the rails; the numbers are in 3f, and a bench test (10 N.m on the plate, tip shift under 0.5 mm) decides if you still want wheels. The beam sits on the wooden top, the base is 62 mm above the table (the height where the executed tests pass), the wooden table weighs about 45-60 kg (tip safety factor 7-9, sliding 2.6-3.4): **no struts, no clamps, no feet, no sandbags**. The native shoulder pan (-114.9 to +119.9 degrees) faces both rows with 27 degrees of margin at every square **as long as the carriage stops abeam of each square** (the per-move stop of #220), so **no turntable**. Eight different boards (45-60 mm squares, roll-up, hinged) are laid out in `layout_Bwood.json`; each board's pose and surface come from the wrist camera and `BoardSurface`, and the stops follow. **What is not true yet:** the arm cannot play moves in this layout until #220 is merged (tests first, the carriage code is written and under test); the underslung cable chain through a slot in the top is untested; the real friction of the wooden-top screws and the table's weight are assumed.

**Why R is the fallback.** Only the **long arm (+140/+150)** can play 50-60 mm FIDE squares (stock tops out at 27-31 mm, extended at 40-45 mm, rail or not). R keeps the arm facing the boards, moves the carriage only between boards, and has the most margin. **Beam as spine:** a 4080 aluminium beam carries two MGN15 rails directly in its two top T-slots (40 mm apart); it stands on **10 steel strut channels (1-5/8 in, 12 ga) laid across the full table depth in the gaps between boards, each C-clamped to the table's near edge and (R) far edge and levelled on two M8 feet**, so the beam stays straight across the table joint and any height step. The carriage (300 x 155 x 6 mm plate on four blocks) holds the arm base 103 mm above the table, drives on a GT2 belt and NEMA17 (BTT SKR Mini E3 V3 over USB serial), and moves **only between boards** (one stop per board, stroke 4.1 m). A round of 8 moves takes about 12 minutes, set by the arm (80 s per move), not by the rail.

**What each saving costs (savings from the cost model, trade-offs from this document's loads; each applied alone to R).**

| change | saves | what it costs |
|---|---|---|
| Craigslist tables | about $210 | unknown flatness and exact leg span; same table type (Lifetime/Parker 8 ft are on sale at $40-50) |
| **two rows of 4, 2 m rail** (B) | about $380 (includes dropping the sandbags) | base turned 90 degrees to the rail, pan used to 115 degrees (real calibrated range -114.9..+119.9; 2 files per stop pass, 3 fail by 1 degree), 4 stops per board, carriage moves between pick and place (benign: section 6b); 1.5 m cross-bars (stiff steel strut, more lever, fewer); carriage plate narrowed to 160 mm; **planner clearance not yet run for this layout**; tables side by side 1.52 m deep |
| 6 cross-bars instead of 10 | about $120 | beam span 0.6 -> 1.2 m: beam deflection x8, about 0.02 -> 0.13 mm per 100 N IF the 4080's Ix is 4e5 mm4 (assumed: needs the seller's section data); static part is calibrated away; swings add about 0.05 mm |
| one clamp per cross-bar (near edge) | about $90 | the far end can lift: uplift about 18 N per bar end against about 70 N (7 kg) of dead weight over a bar at the carriage, tip SF about 2.2 on assumed masses; less margin when the carriage is far from that bar |
| **one rail line instead of two** (B-) | about $210 | roll stiffness: free play 0.16 mm at 0.5 m reach (twin: 0.08), but elastic roll deflection under swings (15 N.m) of 0.7-3.4 mm if block stiffness is 100-20 N/um (unknown): grasps need about 5 mm, so this is the risky one; **measure on a 20 cm rig first**; a second line can be added later for $140 |
| USB 2.0 repeater for optical USB 3 | about $40 | only if the wrist camera is USB 2.0 (not verified); removes the drag-chain bend-radius risk |
| 18 mm plywood carriage plate for 6 mm aluminium | about $20 | plywood EI is 2.3 x the aluminium's (18 mm vs 6 mm); screws into ply for M3 block bolts need T-nuts or inserts |
| cheaper hardware-store misc | about $50 | plywood chain shelf instead of aluminium angle |
| printed brackets "where loads are tiny" | none left | the belt clamps, idler brackets, motor mount and end-stop flags are already printed (total $3); the load-bearing parts (cross-bars, beam, plate) must not be printed |

**Cross-bar choice (the user asked whether it can be cheaper).** Steel strut channel (Superstrut ZA12HS10EG, 10 ft, $35.57 at Home Depot per the listing; the Home Depot page showed no stock at the store checked) replaces the 13 pieces of 100 x 10 aluminium flat bar (about $455): 10 bars need 3 sticks (4 bars of 762 mm per stick), **about $107**. Stiffness: strut I about 0.18 in4 (77,000 mm4; the figure from the coordinator and the usual 1-5/8 in 12 ga section, not read from a datasheet by me) x E 200 GPa against flat bar 8,333 mm4 x 69 GPa: about 27 times stiffer; a clamp-point deflection of 0.02 mm instead of 0.57 mm under the fault load. The strut is 41.3 mm tall: 41.3 + 38 mm table lip fits a 4 in (101 mm) C-clamp opening with room. It is 41.3 mm wide, so the gaps between boards are 50 mm (not 30 mm). The beam needs no flat bar under the rails (rails go straight in the 4080's two slots, which are 40 mm apart: S = 40 mm; a flat bar was only needed for the old 60 mm spacing). If aluminium flat bar is wanted anywhere, buy long stock and cut it: a 6 ft 6061 3/8 x 4 in bar is about $48.75 (Zoro snapshot given by the coordinator, not checked), about $8/ft against $11-17/ft for pre-cut pieces.

**Table choice (section 3b).** Two **Lifetime 8 ft commercial folding tables (model 22980/2980, 39.9-41.2 lb each, listings $140-239)**, or two used 8 ft folding tables from Craigslist (read live today: **Lifetime 8 ft $50 in Dublin, Parker 8 ft $40 in Campbell**; search link in section 3b). R needs **one 25 lb sandbag per table** (tip safety factor 2.4 in the worst fault, 1.5 without) and rubber pads under the legs; B (tables side by side) does not.

**Approved 2026-11-23: the lean B-wood. The only gate left is the wheel bench test result (3h).** Clocks are not an open item: you own them, they are excluded from the cost, and the 130 mm gaps are sized for a DGT 3000. (The older R / B / B- variants below were never approved.) **Not yet true:** the planner clearance run for B and the final numbers of section 3c (R); a real belt and rail test; the long follower's own calibrated pan range. Nothing here has run on a real rail.

Files: this document; `docs/simul_rail/` (results); `hardware/simul_rail/` (parts, `layout_one_row_two_tables.json` = every position for the renderer).

## 0. Summary

1. **Only the long arm (+140/+150) can play FIDE squares (50-60 mm).** The stock arm tops out at 27-31 mm squares and the extended arm (+50/+50) at 40-45 mm, with or without the rail. The rail adds side-to-side reach, not depth, and depth is what limits them. So the rail is built for the long arm; the stock and extended arms are not simulated in depth for tipping beyond the loads table.
2. **The rail's job is moving between boards, not reaching within one.** With the long arm and a base 40-60 mm above the table, one rail stop per board already covers every square of a 50-60 mm board with margin (section 2), so the carriage never moves while holding a piece. The rail also widens the reach margin by 12-17 mm over a fixed base, which is the difference between feasible and not on 60 mm squares at a low base.
3. **Layout:** one row of 8 needs about 4.15 m of rail and a table about 0.76 m deep; two rows of 4 facing with the rail between need about 2.0 m of rail and a table about 1.4 m deep (the base must turn 90 degrees to the rail). A round of 8 moves takes about 12 minutes either way because the arm move (80 s today) dominates; rail travel is under 3 % of it. The table decides the layout.
4. **Rail:** twin MGN15H miniature rails in the two top T-slots of a 4080 beam, 40 mm apart (S = 40 mm), driven by a GT2 6 mm belt and a NEMA17 on the carriage, controlled by a BTT SKR Mini E3 V3 over USB serial. Block loads are tiny (static safety factor 27 at S = 40 mm, 42 at 120 mm), so the **rail spacing is set by stiffness, packaging and the table anchor, not by strength** (section 4).
5. **Tipping/anchoring:** the carriage cannot tip off the rail (blocks capture it); the failure modes are the beam lifting off the table (solved by cross-bars clamped at both table edges, under 2 kgf per clamp) and the light folding tables tipping or sliding (16-19 kg each: one 25 lb sandbag per table and rubber leg pads give tip SF 2.4 and sliding SF 1.7 per table in the 29 N.m fault case; without them 1.5 and 1.06). See sections 3b and 4.4. Today's C-clamp mount of the long base needs 86-93 kgf per clamp in the same case.
6. **Dynamic checks (section 6b-6d):** a hop of one board pitch with a piece in hand loads the arm and rail by under 4 N.m, saturates no servo and holds the piece with a safety factor of at least 5 in an e-stop, provided the arm is in a compact carry pose (fully extended across the rail it deflects 17-38 mm); power-off falls hit gently (0.2 m/s, impulse 0.1-0.2 N.s) and knock pieces over, with an upright-arm fall loading the base by 12-19 N.m; the real calibrated pan range (-114.9 to +119.9 degrees) makes the two-row layout feasible with 4 stops per board.
7. **Calibration** is per stop: the rail only supplies a coarse position; the wrist camera measures each board's pose and surface at every visit through the `BoardSurface` interface, so table offsets and uneven floors are absorbed there (section 7).

## 1. "Regular, extended, long" in this repo

| name | repo config | links | source |
|---|---|---|---|
| regular | `stock` | stock | stock SO-101 follower; `ik_chess/ik_chess/scene.py` `ARM_PRESETS["short"]` |
| extended | `ext:50,50` (rabhishek100 Extended SO-101) | +50 mm upper arm, +50 mm forearm (165/185 mm) | arm-choice study #31, `src/robot/arms/README.md` ("Answer: the Extended SO-101"), `scene.py` comment "extended = +50/+50 mm (#31)", `geometry.py` `default_square` ("extended 40 mm") |
| long | `ext:140,150` | printed kit, upper arm +140 mm, forearm +150 mm | `AGENTS.md`, `hardware/so101_long_print/LENGTHENING.md` |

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
- The base-height lever of the reach agent (about +5 mm per 10 mm) shows again: 5.5 -> 60 mm gives +21 to +22 mm, and 60 -> 80 mm a further +7 to +10 mm (run at 80 mm: fide_c02, 57 mm squares, 1 / 2 / 8 stops: 58 / 73 / 75 mm; 60 mm squares 45 / 63 / 65 mm; the tallest 112 mm king: 57 mm squares 41 / 56 / 58 mm, 60 mm squares 29 / 45 / 48 mm). **In the folding-table build the base is 103 mm above the table** (stack from the table top: 41.3 mm strut cross-bar + 40 mm beam + 16 mm rail-and-block + 6 mm plate; the rails sit directly in the beam slots; 83 mm above the board plane; earlier drafts said 62 and 82 mm because they left parts of the stack out). Measured at a 102 mm base, fide_c02, 1 / 2 / 8 stops: **57 mm squares 62 / 78 / 80 mm, 50 mm squares 90 / 102 / 105 mm, 60 mm squares 45 / 68 / 70 mm; the tallest 112 mm king: 57 mm squares 50 / 66 / 68 mm, 60 mm squares 39 / 55 / 58 mm**; largest all-green square 65 mm (64 mm tallest set). It helps; nothing needs to change for reach.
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

**Fit.** One row of 8 (section 3) needs 4.29 m x 0.76 m of table (boards of 506 mm, 30 mm gaps, 100 mm pan axis to playing edge, carriage zone). **Two 8 ft x 30 in (2,438 x 762 mm) folding tables end to end give 4.88 x 0.76 m**: four boards per table (2,174 mm of boards and 50 mm gaps on 2,438 mm, 132 mm spare at each table end; section 3 assumed 30 mm gaps, the build uses 50 mm so a 41.3 mm strut bar fits between boards: pitch 556 mm, stroke 4,106 mm, rails 3 x 1,500 mm per line), the table joint falls 264 mm wide between boards 4 and 5, 21 mm of table is left beyond the boards' far border. Depth budget across the 762 mm: 0-65 mm near-edge clamp zone, plate 65-255 mm (rail centre line and pan axis at **160 mm** from the near edge), boards 235-741 mm. Table height assumed 737 mm (29 in; the Lifetime listing says 96 x 30 x 29 in). Two tables side by side (2.44 x 1.52 m) would suit the two-row layout, whose seam would carry the beam; I do not recommend it for the long arm on folding tables (the beam would span the seam with cross-bars 1.52 m long and the carriage plate must be narrower than the 200 mm gap between boards).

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

**Design on two folding tables (the geometry is in `hardware/simul_rail/layout_one_row_two_tables.json`; `tools/layout_geometry.py` derives it and asserts that no cross-bar touches a board, none crosses the table joint, no span exceeds 620 mm, boards fit the table).**
- **The beam is the spine, not the tables.** A 4080 beam (80 wide x 40 tall, lying flat; 4,800 mm = three 1,500 mm pieces + one 300 mm piece; x from 40 to 4,840 mm along the table pair; centre line **160 mm** from the near table edge) carries the rails and ties the two tables together. The two MGN15 rails (3 x 1,500 mm per line, x from 235 to 4,735 mm) screw directly into M3 T-nuts in the beam's two top slots (40 mm apart, y = 140 and 180 mm); the joints of line B are offset 750 mm from line A and both from the beam joints, and each beam joint has a splice plate on the underside.
- **10 cross-bars of steel strut channel (1-5/8 in, 12 ga, half-slot, slotted face up, 41.3 x 41.3 x 762 mm)** lie on the table across its full depth, **in the 50 mm gaps between boards and in the table-end regions, never under a board and never across the joint**: x = 66, 663.2, 1,219.2, 1,775.2, 2,372.4 | 2,504.4, 3,101.6, 3,657.6, 4,213.6, 4,810.8 mm (spans at most 600 mm; the beam bridges the 132 mm across the table joint). (An earlier draft put 100 x 10 mm flat bars at the boards' positions; a board cannot lie on a bar, and the render agent caught it.) Each bar stands on two M8 levelling feet through its lower face (y = 60 and 702 mm); the beam bolts to the strut with M8 bolts, a washer inside the channel and a T-nut in the beam's bottom slot. The beam is levelled on those feet, so table height steps and flex are absorbed there; the boards stay wherever they are.
- **Clamps (the answer to "where do they grip"): 2 per cross-bar, one at each long table edge, 20 in R (10 in B-, near edge only), 4 in C-clamps.** The lower jaw goes under the table's edge lip (the plastic top is about 38 mm thick at the edge); the screw presses on the strut's top 10 mm in from its end: 41.3 + 38 mm plus the pad fits a 4 in (101 mm) opening. The two clamps of one bar are 762 mm apart (not 170 mm), which gives the roll couple its long lever. The near-edge clamps (y about 0-60 mm) stand in front of the carriage plate's rear edge (plate y 65-220 mm), so the plate never meets a clamp screw (up to about 100 mm above the bar). The far-edge clamps sit 21 mm beyond the boards' far border.
- **Loads on those clamps** (long arm, fault envelope 37.4 N.m including the 90 mm lever): the roll couple over a 0.70 m span is 53 N (5.4 kgf) if one bar took it all, about 2 kgf per clamp shared by 3 bars. The clamps hold the bars against walking and lift, not against tipping; hand-tight is enough (the 17 kgf of section 4.4 was for the 200 mm foot plate and is superseded). A strut at I about 77,000 mm4 deflects 0.02 mm at a clamp point under that load (a 100 x 10 aluminium flat bar 0.57 mm).
- **Table tipping and sliding (the real limit).** Each table is only 16-19 kg. With the leg frames about 0.62 m apart across the width (ASSUMED; measure) and the rail 90 mm from the near leg line, fault envelope 37.4 N.m: one table alone has a tip safety factor of **1.5** (18.1 kg), **2.9** with both tables acting together through the beam, **2.4 per table with one 25 lb (11.3 kg) sandbag each** (strapped under the table's centre line to the leg frame). Working set (TCP at most 250 mm up; 15.7 N.m): 3.5 alone, 5.7 with the bag. Sliding on the floor against the 50 N stall force: at mu 0.3 one bare table gives **1.06**, one table with a bag 1.7, both tables with bags (60 kg, joined by the beam) 3.5; **rubber pads under the legs (mu 0.5 or more)** are part of the fix. **Fix specified: one 25 lb sandbag per table under the centre line, rubber pads under all leg ends, the two tables joined by the beam.** The tables' 33-37 kg combined weight clears the 25 kg threshold only because the beam makes them act together. (Variant B puts the tables side by side: 36 kg across a 1.4 m leg span gives tip SF about 6 and sliding SF about 2 without sandbags.)
- **Drag chain (concrete).** One 15 x 30 mm drag chain (bend radius 28 mm), about 2.3 m (3 pieces of 1 m, joined), on the **near (rear) side of the beam**. It lies on a shelf of aluminium angle (at least 40 x 40 mm) bolted into the beam's near-face T-slot every 200 mm, shelf top 2 mm below the beam top (z = 816 mm), projecting 60 mm toward the table edge (y 60-120 mm), so the chain (y 75-105 mm, 30 mm wide, about 21 mm tall) runs above the strut bars (top z = 778) and below the plate (plate underside z = 834). **Fixed end** on the shelf at the beam's middle (x about 2,440 mm, over the table joint), **moving end** on a small bracket under the carriage plate's rear edge (y = 65 mm). Half the stroke (2,053 mm) plus the loop: 2.3 m. The chain carries the servo USB, the wrist-camera cable, the 12 V arm supply and the stepper cable. The shelf angle and bracket are not in the BOM yet (not sourced).
- **End switches** (KW12-3) on the beam's near face at 170 mm beyond the first and last stop (x = 215 and 4,662 mm); the flag on the plate's near edge. **Belt** along the beam centre line y = 160 mm (z about 821 mm), between the two rails; **the two blocks of a pair stand only 8 mm apart (S = 40 mm, 32 mm wide) and the belt is 6 mm: tight, check on the first fit**. Clamped (belt_clamp.stl) at the beam ends, up through the two 14 x 8 mm slots in the plate at dx = +100 and +130 mm and over the 20T drive pulley (dx = +115, shaft along Y) with the NEMA17 on `motor_mount.stl` at the plate's +x end (body on y = 166 to 214 mm, clear of the base frame's footprint).
- **Carriage plate for this build:** `carriage_plate_across.stl`, **300 x 155 x 6 mm, 95 mm behind the pan axis and 60 mm ahead** (the near edge must clear the clamps, the base frame's rear lugs need 77 mm behind the pan axis; plate y 65-220 mm; the first run with 95 mm ahead came within 3.9 mm of the gripper at the near rank, section 3c), arm facing +Y toward the boards, pan axis at the plate centre, base bottom at the plate top. **Stack:** table top z = 737 mm, strut top 778.3, beam top 818.3, rail top 828.3, block top 834.3, plate top 840.3 mm: **base 103.3 mm above the table, 83.3 mm above the board plane**.

## 3c. Planner clearance on the recommended build (R)

PENDING (jobs queued; this section is filled when they finish).

## 3e. Real chess clocks: options, placement, clearance

| clock | housing (mm, long x wide x high) | price seen | source | fits |
|---|---|---|---|---|
| **DGT 1001 universal game timer** (recommended) | 155 x 60 x 42 | $34.95 (US retailer listing) | https://www.uscfsales.com/products/dgt1001-universal-game-timer ; https://www.houseofstaunton.com/products/dgt1001-universal-game-timer | on the 41 mm strut with 5 mm overhang each side; 50 mm gaps |
| **DGT 3000** (FIDE approved, reference) | 166 x 114 x 65 (manufacturer; a retailer says 155 x 115 x 64), 270 g | not found (about $100+, a guess) | https://www.digitalgametechnology.com/products/chess-clocks/dgt3000-fide-approved | needs board gaps of at least 70 mm (overhang 36 mm per side beyond the strut, borders are 25 mm); then the stroke grows by 20 mm per board and the 4.5 m rails still suffice |
| DGT Easy Plus | 135 x 144 x 72 | about 50 GBP / 50 EUR | https://digitalgametechnology.com/products/chess-clocks/dgt-easy-plus | 135 mm wide: needs gaps of at least 100 mm; not recommended |
| generic compact digital clock (Gonetre-class) | 140 x 87 x 50 (5.51 x 3.43 x 1.97 in) | not found (about $15, a guess) | https://www.amazon.com/Gonetre-Digital-Chess-Portable-Design/dp/B0HKM74HXX | 87 mm wide: overhang 31 mm per side, marginal at 50 mm gaps (borders 25 mm), fine at 70 mm |

Other listings seen (not chosen): WE Games 152 x 64 x 51 mm, LEAP-style 165 x 95 x 62 mm, DGT 2010 195 x 105 x 60 mm, DGT 2500 198 x 110 x 60 mm. Button heights are not published; the model uses the top surface + 5 mm and two buttons 32 mm in from the ends of the long axis (ASSUMED; the DGT 1001's real button layout should be checked on the first clock).

**Placement.** The only free flat places within the arm's reach are the strut cross-bars in the gaps between boards (the near strip is taken by the plate, beam, chain and clamps; the table behind the arm is out of pan range; the board border is 25 mm wide). A clock on the strut also sits clear of the pieces: the overhang above the 25 mm border never reaches a piece footprint (they stand at least 7 mm inside the playing area). Options costed: (1) **on the strut to the board's +rail side** (recommended: no table cost, no rail cost); (2) widen the gaps to 70 mm for a DGT 3000 (no rail cost, 102 mm of table spare at the ends); (3) a small shelf on the strut (not needed with the DGT 1001).

**Clearance with the real clock.** The clearance runs (section 3c, 3d) use the DGT 1001 body (155 x 60 x 42 mm on the strut, 83.3 mm above the board plane) as the planner's clock, press it after the move (`Skills.press`, the robot's own end button) and treat the LEFT neighbour's clock as an analytic obstacle.

## 3f. B-wood: your wooden table, two rows of 8 different boards

**Table width (the true number).** Two rows face each other with the rail on the centre line; each side needs the arm zone (the pan axis to the board's near edge, set by the 75 mm housing rule: pan axis at least border + 50 mm from the playing edge), the board with its border, and an outer margin. `ik_chess/scripts/bwood_calc.py`, `docs/simul_rail/bwood.json`:

| largest board | pan axis to playing edge | table width needed (30 mm outer margin) |
|---|---|---|
| 60 mm squares, 25 mm border (530 mm) | 75 mm (the reach optimum for 60 mm squares) | **1,220 mm = 48.0 in** (one 4 x 8 ft sheet: 25 mm of slack each side) |
| 60 mm, 25 mm border | 100 mm | 1,270 mm = 50 in |
| 60 mm, 30 mm border | 100 mm | 1,280 mm = 50.4 in |
| 57 mm, 25 mm | 100 mm | 1,222 mm = 48.1 in |
| 55 mm, 25 mm | 100 mm | 1,190 mm = 46.9 in |

So **30 in is impossible** (two 480 mm boards alone are 37.8 in), **48 in (a plywood sheet) is the real minimum for FIDE-size boards**, and 52 in is comfortable. The design uses the 48 in sheet with the pan axis 55 mm from every board's near edge (the 110 mm carriage plate then just clears the boards). **Length:** 8 ft holds a row of 4 mixed boards plus a clock gap of 130 mm each: row 1 (60, 55, 50, 45 mm squares) 2,270 mm, row 2 (57, 53, 48, 40 mm) 2,164 mm, against 2,438 mm of table.

**Table build: three tops (Home Depot; "snapshot" = a price seen in search listings, the rest are my guesses).** Frame in every case: 2 long and 2 short aprons (on edge, 3.5 in deep, flush under the top), a **centre longitudinal stringer directly under the beam line (choose the straightest 2x4 and shim it)**, cross rails, 4 legs, 4 corner braces. 2x4x8 at $3.72 (#2 SPF 232385) or $4.15 (premium stud).

| top | boards / sheet | frame studs | cost | flatness and what it does to the boards |
|---|---|---|---|---|
| **A. 2x4 planks laid flat (your 12-stud idea)** | 14 boards (3.5 in each = 49 in; **12 give only 42 in, under the 48 in minimum**) | 5 cross rails (every 24 in) + aprons + stringer + legs: about 8-10 | 22-24 studs x $3.72 = **$82-89** + $15 screws = **about $100** | **bumpy**: 2x4s cup 1-3 mm across 89 mm, bow and twist, edges are eased (3-6 mm gaps between planks) and neighbouring boards differ in height by 1-2 mm, so the top needs planing or sanding and shimming. **Rigid boards bridge the ridges (fine); roll-up boards follow them (tilts of about 2 degrees along every plank joint) and a thin roll-up board over 3-6 mm gaps dips between planks**; pieces never fall in (gaps are narrower than their bases). The beam bolts to one straight plank or the centre stringer (shimmed) |
| **B. 7/16 in (11 mm) OSB over a dense frame** | 1 sheet 4 x 8 ft, **$11.53-14.98 (snapshots, model 386081)** | 7 cross rails every 16 in + aprons + stringer + legs: about 12 | 12 studs x $3.72 = $44.6 + OSB $12.6 + hardware $25 = **about $82** | flat and smooth, no joints: an OSB sheet is flat to about 1 mm over a 16 in span; the sheet sags about 0.4 mm between rails under a 40 N point load (estimate; the arm loads go through the beam and stringer, not the OSB); edges swell if damp, flakes are rough: seal it |
| **C. 15/32 in (12 mm) fir plywood (recommended)** | 1 sheet, **$25.48-33.65 (snapshots, Fir 15/32 CDX 915378)** | about 12 (as B) | 12 studs $44.6 + plywood $29.6 + hardware $25 = **about $99** | as B but smoother and a little stiffer (plywood, no flakes), best surface for roll-up boards |
| D. 3/4 in (18 mm) sanded plywood | 1 sheet, $65-71 (SANDEPLY 454559: $68.98 / $70.55) | about 9 (3 cross rails) | 9 studs $33.5 + $68.98 + $25 = **about $128** | flattest, stiffest; the earlier design; no reason to pay the $30 extra |

**Recommendation: C (15/32 in plywood, about $99) or B (OSB, about $82) if $82 matters; not A for any roll-up board.** With the sheet at 12 mm the legs are cut to 725 mm (top at 29 in), the aprons run z 636-725 mm, and the table weighs about 45 kg (plywood about 16 kg, 12 studs about 28 kg: ASSUMED), tip safety factor 7.2-7.8 and sliding 2.6 (`bwood.json`). A plank top (A) is thicker (38 mm: legs 699 mm) and weighs about 60 kg. The B-wood layout JSON uses option C; `table.top_options` lists the rest.

**Mounting.** The beam is bolted through the top and into the centre stringer (not only the top) from below (M6 bolts into T-nuts in the beam's bottom slot, 8.5 mm holes, washers under the top, every 150 mm, 16 bolts) so that the beam, the stringer and the sheet act as one. Loads at the fault envelope (37.4 N.m): roll couple 288 N per side over a 130 mm stance, about 50 N per bolt over at least 6 bolts, against a wood-screw or washer pull-through of the order of 300 N or more (ASSUMED, not tested). **No cross-bars, levelling feet, C-clamps or sandbags are needed.** If the sheet is not flat, plane or shim under the beam with 0.5 mm plastic shims before the rails go on.

**Tipping with the wooden table.** Mass about 45 kg with the 12 mm top (option C), 57-73 kg with 3/4 in plywood or planks (ASSUMED, no weights found). Fault envelope 37.4 N.m over a 1.22-1.32 m width: **tip safety factor 7.2 (45 kg, 1.22 m) to 12.6 (73 kg, 1.32 m)**; working set 17-30; sliding against the 50 N stall force at mu 0.3: **2.6 (45 kg)**, 3.4 (57 kg), 4.3 (73 kg). Table of values in `bwood.json`.

**Carriage: V-wheels versus rails (the user likes wheels; the numbers say no).** A V-wheel gantry on beams screwed to a table has two problems.
1. **No hold-down.** The wheels run in grooves on top of the beams; nothing holds the carriage down. It stays on only by its own weight (carriage plus arm about 37 N): with the wheels 110 mm apart it **lifts off one side above a roll moment of about 2 N.m**, and the arm's swings give 15 N.m and a stall 29 N.m. A real V-wheel gantry wraps around the beam (wheels on the underside too); on a table-mounted beam that needs the beam raised on posts so that wheels fit underneath, which breaks the screwed-down rigidity.
2. **Roll stiffness.** The levers available are small because the arm sits between the boards (anything wider than +-55 mm overhangs a board): wheels at +-55 mm on two 4040 beams, or +-20 mm in the two top grooves of one 4080. Per-wheel contact stiffness k (ASSUMED: V-wheels on aluminium 0.03-1 N/um; MGN blocks 5-100 N/um); tip shift at 0.5 m reach for a roll moment of 15 N.m (swing) and 29 N.m (stall):

| carriage | k (N/um) | roll stiffness (N.m/rad) | TCP shift, swing 15 N.m | TCP shift, stall 29 N.m |
|---|---|---|---|---|
| V-wheels, two beams, lever 55 mm | 0.03 / 0.1 / 0.2 / 1.0 | 363 / 1,210 / 2,420 / 12,100 | 20.7 / 6.2 / 3.1 / 0.6 mm | 40 / 12 / 6.0 / 1.2 mm |
| V-wheels in the 2 top grooves of one 4080, lever 20 mm | 0.03 / 0.2 / 1.0 | 48 / 320 / 1,600 | 156 / 23 / 4.7 mm | 302 / 45 / 9 mm |
| **MGN15H, twin rails S = 40 mm (blocks 30 N/um)** | 30 | 48,000 | **0.16 mm** | 0.30 mm |

The grasp needs about 1 mm of TCP stability under swings (neighbour clearances of a few mm and the calibration errors share the budget), i.e. a roll stiffness of at least 7,500 N.m/rad: V-wheels need at least 0.6 N/um per wheel on the two-beam stance, 5 to 10 times the typical value, and cannot work on one beam. **So the carriage is the MGN15H pair in the 4080's two slots (S = 40 mm), unchanged from B.** If you still want wheels: bench test first (clamp the plate, 10 N.m about the rail axis, measure the tip shift; pass if under 0.5 mm and no lift-off), and the plate is drilled for both. The wheel BOM would be 8 dual-V wheels with eccentric spacers (about $5 each, OpenBuilds-type, not sourced here) and V-slot beams, a similar cost to the rails.

**Both rows with the native pan.** With the carriage stopping abeam of each square (u = 0, the per-move stop of #220) the pan is exactly +92.5 degrees for row 2 and -87.5 degrees for row 1 (base yaw -2.5 degrees balances the range) against the calibrated -114.9 to +119.9: **27.4 degrees of margin at every square of every board (24.9 after the planner's 2.5 degree margin)**. With fixed stops (the windows of section 6d) it is marginal on the behind side. **Recommendation: no turntable**; contingency if the long follower's own calibration range turns out narrower: a turntable on the carriage (a servo plus a bearing, about $60-80, a guess) would give both rows from one pan zero.

**Eight different boards** (`layout_Bwood.json`, `boards`): row 1, 60 mm walnut/maple wood 20 mm thick, 55 mm green/cream roll-up vinyl 2 mm, 50 mm black/grey wood with a 30 mm border, 45 mm red/buff hinged folding board (14 mm, 2 mm hinge gap, 2.7 degree tilt); row 2, 57 mm brown/tan wood, 53 mm blue/white vinyl 5 mm, 48 mm dark/light wood, 40 mm black/white roll-up plastic 3 mm. All sit with the near edge 55 mm from the pan axis; the playing edge is 70-85 mm from it (border 15-30 mm). Each board's pose and height surface are measured at each visit (`BoardSurface`, section 7); with the board top between 2 and 20 mm the effective base height above the board plane varies by 18 mm, worth about 9 mm of reach margin (section 2), absorbed by the 8-stop margin of 57 mm (fide_c02, 60 mm base: 67 mm; 60 mm squares: 57.5; tallest set 37.5 mm for 60 mm squares). The largest board (60 mm) has 25 mm of table to spare and the plate just clears its border. **Clocks:** 130 mm gaps hold a DGT 3000 (114 mm) on the table between boards, with the robot end toward the beam; the clock heights (65 mm) next to the arm's approach to the edge files are untested (the clearance run needs rerunning for the wooden layout).

**Cable chain.** The strut-free table lets the chain go under the top: a 12 mm slot along the beam at y = seam + 48 mm carries a tow pin from the carriage plate to a 15 x 30 mm chain below the top, inside the frame (chain lane z 630-719 mm; the three cross rails need a 100 x 50 mm notch where the chain passes). **Untested and open.** Fallback: the vertical loop of layout B on top, which does not fit these boards' 55 mm near edge.

**Cost (guess): about $700 with the recommended table, about $600 without** (table A $100, B $82, C $99, D $128). Line items in `ik_chess/scripts/simul_rail_cost.py` (B-wood: 4 MGN kits $280, 2 beam pieces $70, T-nuts $30, electronics and drive $128, chain $24, USB repeater $15, misc $40, ply plate $10). A one-rail-line version saves about $140 (roll stiffness halves).

**Open items for B-wood:** (1) #220 (per-move stop and carry hop) merged and the g1f3-style cases passing in this layout; (2) the underslung chain; (3) the clearance and executed runs for the wooden layout (clocks on the table, different board heights); (4) the table's real mass and the screw pull-out; (5) the long follower's own pan range; (6) a bench test of the plate if wheels are wanted.

## 3g. B-wood lean: wheels, the arm's own servo bus, a loose cable (why it was $700 and what $340 gives up)

The $700 was: 4 MGN15 kits $280, drive and electronics $128 (NEMA17 $25, SKR board $35, 24 V supply $25, pulleys, belt, switches), chain $24, USB repeater $15, 4080 beam $70, T-nuts $30, misc $40, ply plate $10, table $99. Aluminium is cheap; the $280 for linear rails and the $128 for a stepper system are not. **Lean total about $355 (guess; was $340 before the hold-down wheels)**:

| line | USD (guess) | note |
|---|---|---|
| table, option C (15/32 plywood + 12 studs + hardware) | 99 | plywood $25-34 and studs $3.72 are Home Depot listing snapshots |
| two V-slot 2040 beams, 2.4 m each (6 x 1 m pieces) | 70 | not sourced |
| 12 V-wheels (8 top + 4 hold-down) with eccentric spacers | 55 | was 8 wheels $40; the hold-down needs 4 more (3h) |
| carriage plate (plywood scrap) | 10 | |
| STS3215 12 V servo as the drive | 25 | Amazon listing: one servo with a driver board $24.78 |
| GT2 60T pulley, 2 idlers, 5 m belt, printed hub | 33 | |
| two 3 m USB 2.0 cables (instead of a repeater, contingency) | 16 | only needed if the existing cables do not reach |
| T-nuts and bolts for the beams | 20 | |
| hardware store misc | 25 | |
| printed PLA parts | 3 | |
| **total** | **about $355** | about $580 if the bench test fails and MGN15 rails are added (+$240) |

Parts you may own already (noted, not counted): belts, pulleys, idlers, end-stop switches and spare steppers from your printers (could cut about $35); a 12 V supply with spare current.

**What each cut costs:**
1. **V-wheels instead of MGN15 ($280 to $110: wheels $40 plus beams $70).** The stiffness caveat of section 3f stands: wheels on two table-mounted beams have no hold-down (the carriage lifts off one side above about 2 N.m of roll moment) and, at the assumed 0.03-0.2 N/um per wheel, let the tip move 3-21 mm per 15 N.m swing against 0.16 mm for the rails. **It is a go / no-go on a 30-minute bench test**: clamp the plate, apply 10 N.m about the rail axis, measure the tip shift at 0.5 m (pass: under 0.5 mm, no lift-off). A cheap fix to try if it nearly passes: sliding T-nuts in the beams' side slots as hold-down (steel in aluminium: stiff vertically, needs lubrication). If it fails, the beams stay and MGN15H rails go in their top slots: +$240.
2. **Drive on the arm's own servo bus (saves about $70: no NEMA17, SKR, 24 V supply, switches).** One STS3215 (the arm's servo; 12 V, **stall 30 kg.cm = 2.94 N.m peak, rated 10 kg.cm = 0.98 N.m continuous, 2.7 A stall, 45 rpm no-load, 12-bit magnetic encoder 0.088 degrees, up to 253 servos on the bus**; from distributor listings, not the Feetech datasheet). With a **GT2 60T pulley (38.2 mm pitch diameter, 120 mm of belt per turn)**: belt speed **90 mm/s no-load, about 60-70 mm/s loaded**, so a 0.5 m hop takes 6-8 s (the arm's move is 80 s) and the whole 2.3 m stroke 25-40 s; a 20T pulley would give only 30 mm/s and is too slow. Force: **51 N continuous (rated), 154 N peak** at the pulley, against 4 N of acceleration force and the 50 N fault stall of the arm: enough, marginal for the fault only. **Resolution: 0.029 mm per encoder count**; the gearbox backlash (assumed 0.5-1 degree) is 0.17-0.33 mm at the belt, well inside the vision calibration. **Multi-turn:** 2.3 m is 19 turns; the encoder is single-turn, so the controller counts wraps in wheel mode (at most 0.75 turn/s, no ambiguity at 50 Hz) or uses the servo's multi-turn mode if it has one (the distributor pages do not confirm it by name: check the datasheet); **absolute position is lost at power-off**, so **home by a gentle stall against the end stop** (torque limit low, read the load) at start-up. **The Feetech bus and power can take a 7th servo:** the bus is half-duplex 1 Mbaud with 253 IDs; the arm's cable already travels with the carriage, so the 7th servo chains for free; the kit's 12 V 5 A supply carries the arm (all six servos never stall together) plus about 1-2 A peak for the carriage: **measure the supply sag on the first run and upgrade to 12 V 8-10 A (about $20, not counted) if it dips.** Costs: no brake (torque off, the carriage freewheels), the servo's overload protection can trip on a long stall, and the drive is slower than a stepper (0.09 m/s).
3. **Loose cable loop instead of the drag chain (saves $24) and no USB repeater (saves $15).** The arm's bus cable, the wrist camera's USB cable and the 12 V line run from the carriage to the table end. With a 2.3 m stroke the slack needed is about 1.2 m each way: let the bundle hang in a loop **through the slot in the top and below the table (700 mm of free space under a 29 in table)**, held by a spiral wrap ($8, not counted). **No USB repeater if the existing camera cable is 3 m or longer and the camera is USB 2.0 (unverified); otherwise two 3 m USB 2.0 cables (included, $16).** Reliability: a free loop can snag on the frame and flexes the cable at the same spot every stroke; budget for replacing the camera cable once.

So the lean B-wood costs about $355 and trades: roll stiffness (wheels: unproven, bench test needed), position loss at power-off (homing at start-up) and drive speed (0.09 m/s) against the $700 design. **Recommendation: build the table and beams first, do the bench test with the wheels ($40), and only then decide between wheels and rails.**

## 3h. DECISION (2026-11-23, user: "simul: yes") and the plan: lean B-wood, wheel bench test first

**Decision:** build the **lean B-wood** (own wooden table, two 2040 V-slot beams, V-wheel carriage, the arm's own STS3215 servo and a GT2 belt as the drive, loose cable loop). **The V-wheel bench test is the go / no-go**; if it fails the same beams take MGN15H rails (variant B-wood, about +$240). Nothing is bought, printed or cut until you do the test. All prices below are guesses unless marked "listing"; links come from web searches on 2026-11-23 and the prices were not readable, so check each page before you buy (especially the slot type, V-slot and not T-slot, and the 5 mm bore).

**One correction to the earlier lean plan (read this).** Wheels that only sit on top of two beams have nothing holding the carriage down. The arm and carriage weigh about 37 N and the wheels are 45 mm from the centre, so one side lifts off above **37 N x 0.045 m = 1.7 N.m of roll moment**, and the arm's working moment is 9 N.m (15 N.m when it swings, 29 N.m at the extreme). Plain top wheels therefore cannot work; the design needs a hold-down. The cheapest one is **4 more wheels that run on the beams' inner faces and are pre-loaded by their eccentric spacers**, so the carriage is clamped between the two beams. The kit is 12 wheels (8 top + 4 hold-down), not 8. The bench test measures exactly this.

### Phase 1: the test kit (about $45 of extras if you reuse printer wheels, about $70 all new, PLUS the real beam pack $60-70 that you need whether the test passes or fails; nothing is printed)

| item | what to buy | link (search result 2026-11-23) | USD (guess) | you may own it |
|---|---|---|---|---|
| **the real beams, buy now** | **6 x 1000 mm 2040 V-slot** (anguadar 6-pack; check V-slot, not T-slot) | https://www.amazon.com/Aluminum-Extrusion-Engraving-Furniture-Workbenches/dp/B0B9WYKGWZ | 60-70 (guess; not read) | |
| joiner plates | 4 straight (I-shaped) joining plates for 2040 plus 20 slide-in M5 T-nuts | search "2040 straight connector plate I shape" (not sourced) | 12-16 | |
| 12 V-wheels | 24 mm POM V-wheels with 625 bearings, **2 packs of 10** (Redrex 10-pack) **or** any 12 "Delrin dual V wheel" kits (OpenBuilds style, e.g. Maker Store USA) | https://www.amazon.com/clp/B07Q5WN3GK ; https://makerstore.cc/product/dual-v-wheel-kit-delrin/ | 20-25 (2 x 10) | **spare Ender 3 / printer wheels: yes, likely** (they are the same part) |
| eccentric spacers | 20 pcs eccentric spacers, 5 mm bore, 6 mm high | https://www.amazon.com/Eccentric-Spacer-20Pcs-V-Wheel-Printer/dp/B0HJ2J7HKC | 7-9 | printer spares |
| bolts | M5 x 30 screws with nylon-lock nuts (about 24 each), M5 washers | any M5 assortment kit | 8-10 | |
| plate | scrap plywood or MDF, 12-18 mm, 300 x 110 mm, plus 2 offcuts of 2x4 for the hold-down blocks | Home Depot, or your 2x4 scraps | 0-12 | probably |
| 7 mm drill bit | the eccentric spacer's collar needs a 7 mm hole in the plate (the other holes 5.5 mm) | hardware store | 0-6 | probably |
| laser pointer | any red pointer | | 0-7 | probably |
| ballast, bag, stick | a 3.8 kg weight (4 L water jugs, or books in a bag), a 2 kg bag, a 0.5 m stick (broom handle) | | 0 | yes |
| clamps | 4 C-clamps or F-clamps | | 0 | the table C-clamps you have |

**Why the real beams now (recommendation).** The beams are needed whether the test passes (lean) or fails (MGN15H goes in their top slots). Buying the 6 x 1000 mm pack now costs about **+$45-50 up front compared with 2 x 600 mm test pieces ($17) and nothing extra later** (the same pack is the real beam). It lets you test **across a real butt joint**, which is where a wheel bump would come from. Four of the six pieces make two 2 m test beams (two pieces each, joined with joiner plates); the other two stay in the box. After a pass the pieces are cut to the lengths below and nothing is wasted. Single 2.4-2.5 m lengths do not ship at a sane price in the US: the 2 m pieces found are in 5-packs at about $109-116 (eBay, VEVOR) or $45 each (a Newegg 8-pack), and a 2 m piece ships oversize; the 6 x 1000 pack with joints is the cheap way.

### Phase 1: the 30-minute test (for a beginner)

![wheel bench test](simul_rail/wheel_bench_diagram.png)

*Set-up.*
1. **Make the plate.** On the 300 x 110 mm plywood plate draw a centre line along the 300 mm side. Mark **4 top-wheel holes per side** at 40 and 120 mm either side of the plate's centre, 45 mm either side of the centre line (8 holes). Drill the 8 holes 5.5 mm; on **one side only** drill the 4 holes 7 mm (these take the eccentric spacers).
2. **Mount the 8 top wheels:** bolt through each hole, put the spacer (eccentric on the 7 mm side, plain on the other) between plate and wheel, wheel on the bolt below, nut on top. The wheels' V-edge must sit **in the V-groove on the top face** of each beam (the beam stands on its 20 mm edge, 40 mm tall).
3. **Lay the beams** parallel on a stiff table or workbench, **90 mm apart centre to centre** (so 70 mm between the inner faces), **each beam made of two 1000 mm pieces butt-joined** (see the joint recipe below; put the two joints at different places, at least 300 mm apart), and clamp each at both ends. Check the gap with a ruler at both ends. Make the plate's travel cross **both** joints.
4. **Make the hold-down:** screw the two 2x4 offcuts under the plate between the beams, each carrying two wheels (one on each inner face, 80 mm either side of the plate centre, about 20 mm below the beam tops). Pre-load them with the eccentric spacers so each wheel just grips its inner face (turn until a **finger push moves the plate along the beams without a bump but you cannot wiggle it sideways**).
5. **Free-roll check.** Slide the plate along the full length by one finger, **across both joints**. It must roll smoothly, with no tight spot and no click or bump at a joint. Write down the force you feel (light, medium, hard).

*The twist.*
6. Put the **3.8 kg ballast on the plate's centre** (this is the weight of the arm).
7. Clamp the 0.5 m stick to the plate so it sticks out **sideways, across the beams** (not along them) from the plate's centre.
8. Tape the **laser pointer to the plate**, pointing **the other way across the beams** (away from the stick), at a wall or door **3 m away**. Dark room helps. Mark the dot's position on the wall (tape on the wall). **Joint check:** before the twist, with the ballast on and no bag, push the plate slowly across each joint and watch the dot: it should stay within 1 mm (a step shows as a flick of the dot).
9. **Gently** hang the 2 kg bag from the stick's end (0.5 m from the plate's centre). That is 2 kg x 9.81 x 0.5 = **9.8 N.m about the beam axis**. Wait 10 s. Mark where the dot goes. **Measure the shift in mm.**
10. Take the bag off; the dot should return within 1 mm (if not, note it: that is play). Repeat 3 times, then **flip the stick and the laser to the other side** and repeat twice. Average the shifts.

*Other checks.*
11. **Lift-off:** with the bag hanging, slide a sheet of paper under each top wheel (the plate must still be pinned, the paper must not slide in). Write down which wheels let the paper in.
12. **Physics check (optional, 2 minutes):** take the 4 hold-down wheels off and hang **0.8 kg** (a 1 L water bottle is about 1 kg) on the stick: 0.8 x 9.81 x 0.5 m = **3.9 N.m**, above the 1.7 N.m lift-off line (3.8 kg ballast = 37 N, x 0.045 m = 1.7 N.m), so the plate tips and a top wheel lifts. (0.3 kg would give 1.5 N.m, below the line, and nothing would happen.) This confirms why the hold-down is there.

*Result.* Run `python3 ik_chess/scripts/wheel_bench.py --mass-kg 2 --stick-m 0.5 --dot-mm <the average shift in mm> --wall-m 3.0` (or read it from this table; the dot moves theta x 3 m):

| dot shift for 9.8 N.m at 3 m | roll stiffness K | meaning |
|---|---|---|
| **3 mm or less** and no lift-off and rolls smoothly across both joints | 9,800 N.m/rad or more | **PASS: build the lean B-wood** |
| 3 to 10 mm, or one wheel lifts | 3,000 to 9,800 | **marginal:** tighten the pre-load a quarter turn per wheel and repeat; then try the **T-nut hold-down** (slide-in T-nuts in the beams' side slots under bolted PTFE-taped pads instead of the inner wheels) |
| more than 10 mm, or lift-off with the pre-load right | below 3,000 | **FAIL: use MGN15H rails on the same beams** (+$240) |

The need is 7,500 N.m/rad (about 1 mm of tip stability, `docs/simul_rail/bwood.json`); the 3 mm pass line is that number plus margin. **Send me the dot shift (and the lift-off and free-roll notes, with a photo of the rig if you can)**: it goes into the sim as the carriage's roll spring.

### Phase 2 (only after a PASS): the build

**Table cut list** (Home Depot snapshots: 2x4x8 at $3.72, 15/32 in CDX 4 x 8 sheet at about $30; check that the "2x4x8" is the 96 in board and not the 92-5/8 in precut stud):

| part | qty | length | from |
|---|---|---|---|
| long aprons | 2 | 96 in (full board) | 2 boards |
| stringers under the beams (lean: two) | 2 | 96 in (full board) | 2 boards |
| short aprons | 2 | 45 in | 1 board gives 2 |
| cross rails (7, each notched 100 x 50 mm for the cable loop) | 7 | 45 in | 3.5 boards |
| legs | 4 | 28.5 in | 3 per board, 2 boards |
| corner braces / spares | | | the remaining 1-2 boards |
| top | 1 sheet | 4 x 8 ft | with a 12 mm slot, 2.38 m long, 22 mm off the centre line (jigsaw, drill a start hole) |

12 boards in all ($44.6). Build steps: (1) cut and screw the apron frame with 3 in deck screws and glue; (2) add the two stringers 45 mm either side of the centre line, the 7 cross rails (notched), the 4 legs and corner braces; (3) check the frame is flat (straightedge, shim) before the top goes on; (4) screw the sheet down; cut the cable slot; (5) mark the beam lines 90 mm apart and drill 5.5 mm holes every 150 mm from the underside; (6) bolt the beams through the top into T-nuts (M5), check parallel to 0.3 mm over the length and level to within 0.5 mm; (7) assemble the carriage; (8) servo, belt, cable loop; (9) homing, calibration (section 7).


**Beam joints (each line is three pieces, two butt joints).** Every wheel, top and hold-down, crosses them, so a step there is a bump in the carriage. Recipe:
1. **Where:** each line runs x = 60 to 2440 mm in three pieces, each at most 1000 mm. **Line A joints at x = 1060 and 2060 (pieces 1000 + 1000 + 380); line B joints at x = 440 and 1440 (pieces 380 + 1000 + 1000).** The joints of the two lines are at least 380 mm apart, so at most one beam's wheels are on a joint at any time (the carriage's wheel group is 240 mm long). A joint cannot avoid every stop (the carriage stops abeam of every square), so the joint has to be good enough to rest a wheel on: step 0.05 mm or less.
2. **Joiner:** the joiner plates go in the **upper slot of the beam's OUTER face** (30 mm above the table: above the 20 mm of the thickest board, and off the wheels' inner and top grooves). Slide-in M5 T-nuts, two screws per side per joint, snug but not tight.
3. **Align:** before tightening, lay the two pieces **top face down on a flat reference** (a glass or granite tile, or a steel straightedge with the grooves up against it) and press them together; tighten the joiner screws; then check both faces with a straightedge and a 0.05 mm feeler (or drag a fingernail: you should not feel it). Square-cut the ends with a fine file or a chop-saw cut; dress the joint with a **very light pass of 400-grit on a flat block (sand the ridge, never the groove)**; remove burrs from the groove edges with a fine file. Re-check the step after the beam is screwed down (the table top can pull a joint).
4. If a joint cannot be made under 0.1 mm, fit a single 2 m piece for the middle of that line (2 m pieces ship oversize and cost about $22-45 each) or use the MGN15H fallback, which has the same joint issue handled by the rail kit.

**Shopping, split:**

*Home Depot (or any lumber yard):* 12 x 2x4x8, 1 x 15/32 in CDX 4x8, 100 x 3 in deck screws, wood glue, 8 corner braces, 4 rubber feet or levelling feet, spiral cable wrap, sandpaper. About $100-115 with the table hardware ($99 in the cost model).

*Online:* 6 x 1000 mm 2040 V-slot (bought in phase 1; the anguadar 6-pack, https://www.amazon.com/Aluminum-Extrusion-Engraving-Furniture-Workbenches/dp/B0B9WYKGWZ, about $60-70); 12 V-wheels and spacers (as in the test kit, already bought); STS3215 12 V servo with the FE-URT-1 board (e.g. https://www.amazon.com/High-Torque-SO-ARM100-Industrial-Grade-FE-URT-1-Conversion/dp/B0H2GS6CLR; a listing showed $24.78; check that it is the 12 V C018 model); GT2 60T pulley, 8 mm bore (https://www.amazon.com/BALITENSEN-Aluminum-Timing-Pulley-Printer/dp/B078SFMC7K; some listings say a 5 mm bore, ask or check); GT2 idlers and 5 m belt (rows 11 and 12 of section 12); M5 T-nuts and bolts; two 3 m USB 2.0 cables if the camera cable is short.

*Printed parts (all well inside the X1C 256 x 256 and MK3S+ 250 x 210 beds, the largest is under 120 mm):* servo mount (new, replaces `motor_mount` of the NEMA17 build), pulley hub (60T pulley to the servo horn), belt clamps (2), idler bracket (`idler_bracket`, `belt_clamp` exist in `hardware/simul_rail/tools/build_rail_parts.py`). The carriage plate is plywood, not printed. The existing endstop flags are not needed (homing by stall).

*Order of work:* test kit, bench test, **go / no-go**, then (1) buy the lumber and the beams, (2) table, (3) beams, (4) carriage and drive, (5) software (below) in parallel, (6) first slow run with no arm, (7) the arm, (8) calibration, (9) a game.

### The software list (issues linked to #202)

1. **STS3215 carriage driver** (`src/robot/...` carriage module): position mode with a multi-turn count (the 12-bit encoder wraps every 120 mm of belt; the driver counts wraps), speed and acceleration limits (the servo's own), homing by stall against the end of travel with a current limit (never against the arm), soft limits, and a watchdog. Never run on the real arm unattended; stall detection log-only at first, motor-protection limits stay.
2. **Sim carriage model:** the slide joint of #220 gets the servo's speed and acceleration, the belt compliance, and the **measured wheel roll spring from the bench test** (`wheel_bench.py` output) so the sim sees the roll deflection under the arm's moments.
3. **#220 integration:** `rail_to` calls the carriage driver (real) or the sim joint; the same stop/hop API; carry hop with the held piece; the per-stop calibration (section 7).
4. **Bench result and analysis:** the test log goes into `docs/simul_rail/` with `wheel_bench.py`'s output.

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

**Recommendation: S = 40 mm (rails 4 cm apart, in the two top T-slots of the 4080 beam: no flat bar needed), block spacing Lb = 160 mm (set by the base-frame lugs, section 9). Free play of 10 um over 40 mm tilts the carriage by 0.25 mrad = 0.13 mm at 0.5 m reach (S = 60: 0.08 mm); static tilt is calibrated away per stop. The user's other agent's suggestion ("several cm apart") is consistent, but the reason is stiffness and play, not overturning strength: at S = 40-160 mm the block safety factor never drops below 27.** (Plates are drawn for S = 40 mm and Lb = 160 mm, section 9; the block loads above were computed with Lb = 120 mm, conservative for the pitch moment. A coordinator note said the 4080's outer slots are 60 mm apart; a standard 4080 has two slots per 80 mm face, 40 mm apart, so S = 40 mm is what the profile gives; verify on the delivered beam.)

### 4.3 Beam, joints and supports

- **Backing:** the MGN15 rails screw into M3 T-nuts in the 4080's two top slots (standard hobby practice: the rail follows the extrusion; typical profile straightness is a few tenths of a mm per metre, which the per-stop calibration absorbs; only repeatability and local waviness matter; if the delivered extrusion is too wavy, a thin precision strip under the rails is the fallback). The earlier flat-bar seat is dropped.
- **Joining beyond 1.5 m:** the beam (4 pieces) and the rails (3 pieces per line) are cut in 1.5 m pieces anyway. Stagger the joints: rail line A joints, rail line B joints (offset 750 mm) and beam joints (the 4080 pieces butt, with a splice plate on the underside) all at different positions, at least 250 mm apart, each rail joint over a continuous beam piece (never over a beam joint), ends cut square, step at the rail joint under 0.05 mm checked with a straight edge and shim, gap under 0.1 mm, blocks passed over the joint before final tightening. This is standard practice but unverified here: **the first physical test is to run a block over each joint with an indicator.**
- **Supports (levelling and anchoring), as built for the folding tables (section 3b):** ten steel strut cross-bars (41.3 x 41.3 x 762 mm) across the table depth, in the gaps between boards, each on two M8 levelling feet and clamped at the table edges; the beam bolts onto them. The feet let the beam stay straight over an uneven table, a step between two tables, or an unlevel floor: the beam bridges, the feet absorb the unevenness, the beam is levelled once with a long straightedge and a level.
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
- **Clocks.** The user owns DGT 3000 clocks and wants them in the simul: one per board in the 130 mm gaps, pressed by the robot (section 3e has the placement, the press and the clearance). Clocks are not in the cost and are not an open question.
- **Recovery.** Carriage lost steps or a bump: re-home at the next stop change (the end switch costs 20-40 s), re-measure the rail axis table entry for that stop. Human nudges a board: the per-visit pose scan absorbs it. Piece dropped: the existing "paused" state, announced; rail motion is inhibited while paused. USB loss: the driver stops on timeout. Opponent move not recognised: the board is skipped and a human is asked.

## 9. Printed and fabricated parts

All printed parts are PLA, are modelled in the repo's usual flow (trimesh, shapely and manifold3d scripts, STL out, bed check; `hardware/simul_rail/tools/build_rail_parts.py`), and fit both beds (X1C 256 x 256 mm, MK3S+ 250 x 210 mm); all are watertight (`hardware/simul_rail/parts_check.json`, picture `hardware/simul_rail/drawings/rail_parts.png`, looked at).

| part | size (mm) | fits X1C / MK3S+ | note |
|---|---|---|---|
| `motor_mount.stl` | 80 x 46 x 6 | yes / yes | NEMA17 pilot and 31 mm pattern, two tension slots |
| `belt_clamp.stl` (x2) | 30 x 14 x 8 | yes / yes | GT2 6 mm tooth-side pocket, M3 |
| `idler_bracket.stl` (x2) | 30 x 24 x 20 | yes / yes | 20T idler, M5 shaft |
| `endstop_flag.stl` (x2) | 40 x 20 x 24 | yes / yes | KW12-3 seat plus flag |
| `carriage_plate_across.stl` (one row), `carriage_plate_along.stl` (two rows) | 300 x 155 x 6 and 300 x 110 x 6 | no (not printed) | references for the 6 mm aluminium plates, S = 60, Lb = 160: four MGN15H 25 x 25 mm M3 patterns at (+-Lb/2, +-S/2) and the four M5 lugs of the base capture frame (`base_frame_spec.json`: (+-35, -71.2) and (+-40, +30.8) mm from the pan axis). `across`: arm faces across the rails (one-row layout); `along`: arm faces along the rail with the pan axis moved 48 mm along the rail (two-row layout). Lug heads clear every block footprint by 5.4 mm (across) and 4.6 mm (along); with the pan axis at the plate centre the along orientation puts a lug under a block (-1.0 mm), hence the offset |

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

### B-wood stations: off-centre, fixed per board (user decision 2026-11-25: "17 cm off centre is OK; don't want to spend too much money")

The carriage parks at a fixed station per board and never moves during a move. At the board's dead-centre the arm (pointing along the rail, pan range about -115..+120 degrees) cannot reach the half of the board behind it, so every B-wood board has 11-17 unreachable squares there. Parking the arm about 17 cm toward the -x end of its board puts the whole board beside or ahead of the arm, at the price that the board's far end is then about 43 cm away, near the arm's 48 cm reach. Kinematic reach, 15 degrees of tilt, pawn and king grasp heights, long arm, simulation (`scripts/reach_bwood.py`, dibs 6335-6342, 6368-6369, 6390). Approved: a uniform station 170 mm toward -x of each board's centre.

**NOT final: see #345. STATUS (2026-11-25 13:55), NOT verified: executed placement fails on boards 3, 5, 7 (12-40 mm errors, stalls), diagnosis pending.** What is and is not established by `scripts/station_sweep.py` (dibs 6894-6901, simulation, long arm, dx -170 mm, run on commit 182b4e9b, i.e. WITHOUT #335/#339 (twin state from constants), merged into this branch afterwards): the kinematic heat maps show every square within 15 degrees on the final layout (that is all they show). The executed pawn hops (15 per board, rank 1 then rank 8) completed on boards 1, 2, 6 (mean 0.8-2.3 mm, max 2.2-6.2 mm) and nearly on board 0 (14/15; the one refusal is the unreachable a8 of the 60 mm board); stopped on board 4 (7/15, h8 out of reach, the untrimmed board); and FAILED on boards 3, 5, 7: 12-40 mm placement errors and stalls ("jaw closed on nothing", a torque-path refusal), cause not yet known (carried twin state #330, grasp, release and IK target are all candidates; none is established, and square size does NOT separate the failures (board 5, 53 mm, failed while boards 2 and 6, 50 and 48 mm, worked)). The single-descent plan stage refuses 4-11 squares per board at the 0.6 mm clearance threshold with the clearance search off (not final: the real pick flow tries more). Nothing above is evidence that the off-centre plan works; the dx 0 baselines (dibs 6947-6950) and the per-hop diagnosis are pending. No layout default depends on this.

**FINAL-LAYOUT SWEEP (dibs 6912, 6914; 55 mm stand-in in row 1 #0, row 2 #0 trimmed 15 mm), executed 15-hop pawn walk: NOT passing at the far corners.** Row 1 #0 (55 mm): 15/15 hops, mean error 1.0 mm, max 1.9 mm, BUT the pawn placed on a8 ends leaning 20.4 degrees (the swept `tilt` is the PIECE's tilt after the release). Row 2 #0 (57 mm, trimmed): 8/15 hops (mean 1.1 mm); h8 is placed with the pawn leaning 15.7 degrees, and the next hop (h8 to g8) is refused at the pick: "plan_grasp: IK infeasible for every yaw/tilt | UNREACHABLE_FROM_STATION: the square at (522, 1102) mm is 615 mm from the pan axis". So the kinematic heat maps (a point at grasp height reachable within 15 degrees) are TOO OPTIMISTIC for the far corners: the planner also needs the approach column above the square (and a grasp) at that radius, which is out of reach at about 600 mm. The "trim fixes h8" statement above holds for the point-reach heat map only; executed, h8 is placeable but leaning, and not re-pickable.


| Board | centre x (mm) | station dx (mm) | station x (mm) | unreachable squares at 15 deg |
|---|---|---|---|---|
| row 1 #0, 60 mm wood | 303 | -170 | 133 | **1 (a8)**: best of every combination tried |
| row 1 #1, 55 mm roll-up | 943 | -170 | 773 | 0 (window -180..-140) |
| row 1 #2, 50 mm wood | 1548 | -170 | 1378 | 0 (window -230..-130) |
| row 1 #3, 45 mm folding | 2108 | -170 | 1938 | 0 (window -260..-110) |
| row 2 #0, 57 mm wood | 323 | -170 | 153 | 1 (h8) as laid out; **0 with the board moved 15 mm toward the rail** |
| row 2 #1, 53 mm vinyl | 943 | -170 | 773 | 0 (window -210..-150) |
| row 2 #2, 48 mm wood | 1527 | -170 | 1357 | 0 (window -260..-130) |
| row 2 #3, 40 mm roll-up | 2054 | -170 | 1884 | 0 (window -260..-110) |

- **Row 2 #0 (57 mm, wood):** the 15 mm move toward the rail is blocked as laid out, because the board's near edge already touches the beam; it needs 15 mm taken off that board's 25 mm rail-side border (the border would be 10 mm there). Possible only because it is a wooden board the user builds; to be decided when building.
- **Row 1 #0, the 60 mm board (FIDE 3.3.1 allows 5-6 cm, so it must work):** the only configuration found with 0 unreachable squares is station dx -190 mm with the board 60 mm nearer the rail, which is impossible: its near edge already touches the beam and its border is only 25 mm, so even a border-free edge moves it at most 25 mm. So a8 stays unreachable at 15 degrees on this board under the off-centre plan (it needs 30 degrees: yellow on the heat map). A base turntable would reach all 64; **considered, declined (cost)**, see the decision below.
- Station x lies inside the carriage travel (58-2288 mm) for every board. Clearance to the table end, the neighbouring boards, the clocks and the carriage plate is NOT checked.

### DECISION (2026-11-25, user: "no turntable"): the B-wood plan (kinematic reach only; executed placement NOT verified, see status)

**NOT final: the layout and the 15 mm trim are not verified, see #345 (far corners lean or cannot be re-picked in the executed sweeps).** The user declined the base turntable (**considered, declined (cost)**; it was an estimated $120-250, unsourced). The B-wood plan is therefore the user's choice for stations and the two #0 boards (a decision, not a verified result):

1. **Stations:** off-centre and fixed, dx -170 mm toward -x of every board's centre (approved at 17 cm). `Layout.station_dx` carries it; `scripts/rail_bwood.py` sets it to -0.170 for all 8 B-wood boards (`STATION_DX_MM`); `Skills.rail_station()` uses it unless `Skills.station_dx` is set explicitly. R and every other layout keep 0. Test: `tests/test_bwood_station_default.py`.
2. **Row 1 #0 (60 mm slot): a board with squares of 57 mm or less goes in the simul** (FIDE 3.3.1's 5-6 cm still applies to the real game rules; the simul stand's slot just cannot hold the 60 mm board at 15 degrees). The sweeps and heat maps use a **55 mm** board with 25 mm borders as the stand-in (a 57 mm board behaves like row 2 #0 below). Build note: any board with <=57 mm squares and a border of 25 mm or less, near edge against the beam, centre x 303 mm; nothing else on the table moves.
3. **Row 2 #0 (57 mm wood): trim 15 mm off the 25 mm rail-side border** (it becomes 10 mm; the other three borders stay 25 mm). That moves the playing area 15 mm nearer the rail, which brings h8 within 15 degrees from the station, **with only 5 mm of margin** (it needs 15 degrees at the limit; any build error toward the far side loses it). Build note: cut after gluing, the cut edge against the beam, re-check h8's reach on the finished board with the real arm before relying on it. The board's slab is a wooden board the user builds, so the trim costs nothing.
4. **Graveyard (user, 2026-11-25, verbatim): "ok maybe you can have the robot move along the slider then".** Captured pieces go in orderly rows ON THE TABLE (no bin, no tray, no cup). Reading of the coordinator, told to the user (they can correct it): the carriage may slide along the rail ONLY to put a captured piece into its table slot; the robot's own move is still made from the fixed station at dx -170 mm, so the fixed-station rule for moves stands (rail otherwise only for hops between boards). Capture flow: pick the captured piece at the station, slide, place it in the next free slot, slide back to the station, make the move. The carriage tray and the hand-over cup analyses below are superseded (kept as the record of what was considered).
5. **Layout defaults:** nothing else changes until the slot analysis below is reported.

Final-layout runs: `scripts/station_sweep.py BOARD -170 final` and `scripts/station_heatmaps.py OUTDIR BOARD final` (`reach_bwood.apply_final` rewrites the two #0 boards in memory; in the sim the trimmed board keeps a uniform 25 mm border, so its slab reaches 15 mm toward the beam that is not modelled).

### Graveyard (#324): orderly slots on the table (user decision 2026-11-25: "we don't need a bin or a bucket, just place them orderly on the table"; B-wood)

Today no simul layout has a graveyard the carriage-fixed arm can reach: the layouts set `tray_gap=0.6`, which puts every tray slot 0.9-1.0 m from the pan axis, so a capture fails with "no free graveyard slot" (issue #324; strict xfails in `tests/test_simul_graveyard.py` for all 8 R boards, all 8 B-wood boards and the sw_reti_6 capture). The design target is up to 15 captured pieces plus a spare queen per board, in orderly slots on the table.

**Analysis for B-wood** (`scripts/graveyard_design.py`, PR #315; simulation, KINEMATIC reach only; dibs 6766-6773). For each board and station it takes the free table cells beside the board's own row (not under a board with its border, a clock, the two beams AND the 70 mm channel between them, or the table edge; 10 mm from the table edge), keeps the cells where the arm can place a pawn and a queen on the TABLE (TCP = table top + grasp height) at <= 15 degrees of approach tilt, and fits the best axis-aligned grid of slots at pitch = the widest base of the board's piece set + 12 mm. Best number of slots (needed: 16):

| Board | squares / pitch | dead-centre station | off-centre station (-170 mm) |
|---|---|---|---|
| row 1 #0 wood | 60 mm / 54.8 mm | 3 | 0 |
| row 1 #1 roll-up vinyl | 55 / 54.5 | 4 | 4 |
| row 1 #2 wood | 50 / 55.8 | 5 | 4 |
| row 1 #3 hinged folding | 45 / 39.7 | 11 | 11 |
| row 2 #0 wood | 57 / 54.8 | 4 | 0 |
| row 2 #1 vinyl | 53 / 39.7 | 8 | 5 |
| row 2 #2 wood | 48 / 54.5 | 5 | 4 |
| row 2 #3 roll-up plastic | 40 / 38.0 | 16 | 15 |

- **Tilt is not the limit:** every slot found is reachable at 0 degrees of tilt for both the pawn and the queen. Reach DISTANCE and free space are the limits.
- **Only the smallest board (row 2 #3, 40 mm squares, 26 mm bases) gets 16 at the dead-centre station; most boards get 3 to 8.** With the current layout (boards 130 mm apart, a 114 x 166 mm clock in each gap, the beams on the table against the boards' near edges, far margins of 25-155 mm) there is no table beside a big board that is both free and in reach.
- **The off-centre station is worse for a graveyard, not better:** at dx -170 mm the station side (-x) of the board is BEHIND the arm (the arm faces +x along the rail; nothing behind v = -100 mm is reachable), so the board's nearer gap is unreachable and the +x side is 170 mm farther away. Boards 0 and 4 (the 60 and 57 mm boards) get 0 slots.
- **Space per board:** a 4 x 4 grid needs 219 x 219 mm (43 mm bases, pitch 55 mm) or 152-159 mm square (26-28 mm bases): 0.03-0.05 m^2 per board. A 2-wide strip fits the 130 mm gap (2 x 55 = 110 mm) but only the first 250 mm or so of it from the beam is within the 480 mm reach radius, which gives 2 x 4 = 8 slots at best, and the clock currently sits in exactly that stretch.
- **So 15 + a spare queen per board does not fit in reach at the current B-wood geometry.** To get it: (a) move the clocks out of the reachable gap stretch and accept 8 slots (2 x 4) per board (the 9th capture needs a rule: overflow to a shared bin, or the opponent keeps the rest); (b) space the boards farther apart AND put the slot patch within 480 mm of the station on the +x side (about +250 mm per gap, table 2.44 m -> about 3.2 m) which still leaves only the first 4 rows in reach; or (c) a bin or a second parking station for graveyard moves (the carriage would then move between the move's pick and place, which the user ruled out).

**Proposed layout change (not applied; waiting for the user):** replace `tray_gap` with an explicit per-board slot list in the layout (new `Layout.graveyard_slots`: world xy of each slot, in fill order nearest the arm first, plus the spare-queen slot), generated per board by `scripts/graveyard_design.py` for the chosen station; `tray_slots(k)` returns it; the clocks move out of the slot stretch. Until that lands the #324 strict xfails stay.

### Graveyard, report for the off-centre plan (2026-11-25; the user picks the sub-choice; layout NOT final: see #345)

With stations fixed at dx -170 mm and no turntable, there are two ways to hold captured pieces. Kinematic reach only, simulation (`scripts/graveyard_options.py` dibs 6819-6826, `scripts/carriage_tray.py` dibs 6827-6834); nothing is built into the sim layout yet.

**(A) Orderly slots on the table (the user's first idea): works on 2 of 8 boards.** With the clock moved out of the way (finer clock positions tried), the number of reachable table slots at the -170 mm station (16 needed: 15 captures plus a spare queen) is: row 1 #0 (60 mm) 0, #1 4-5, #2 4-5, #3 **16**; row 2 #0 (57 mm) 0, #1 0, #2 4-5, #3 **15-16**. The station side of every board is behind the arm, so a table patch beside the board is either unreachable or on the far side.

**(B) A slotted tray riding on the carriage, in front of the arm (reachable from every board): 16 slots on 7 of 8 boards at the comfortable pitch.** The tray is a block of slots between the beams (width = the 110 mm channel), starting 110 mm ahead of the pan axis, floor 10 mm above the carriage plate; a slot counts only if the arm reaches it at <= 15 degrees for BOTH a pawn and a queen. Pitch = the board's widest piece base + 12 mm (comfortable) or + 4 mm (tight):

| Board (piece set) | pitch +12 mm: columns x rows = slots, tray length | pitch +4 mm: slots |
|---|---|---|
| row 1 #0 (fide_c02, 42.8 mm bases) | 2 x 8 = **16**, 448 mm | 18 |
| row 1 #1 (dgt_plastic_95) | 2 x 8 = **16**, 446 mm | 18 |
| row 1 #2 (wood_war_admiral_44, 43.8 mm) | 1 x 7 = **7** (pitch 55.8 mm: only one column fits 110 mm) | 18 |
| row 1 #3 (polyhaven_staunton, 27.7 mm) | 2 x 10 = 20 | 39 |
| row 2 #0 (fide_c02) | 2 x 8 = **16**, 448 mm | 18 |
| row 2 #1 (polyhaven_staunton) | 2 x 10 = 20 | 39 |
| row 2 #2 (dgt_plastic_95) | 2 x 8 = **16** | 18 |
| row 2 #3 (kripner, 26 mm) | 2 x 11 = 22 | 42 |

- Every board meets 16 except row 1 #2 (7 at the comfortable pitch; 18 at the tight 47.8 mm pitch, 4 mm between bases: fine for a hand-placed tray, tight for a gripper that must not touch neighbours; the tray needs a slot cup per piece).
- **Space at the +x end:** 16 slots at 55 mm pitch is 8 rows, slot centres out to about 550 mm ahead of the pan axis. For row 2 #3 (station x 1884 mm) 16 slots need only 8 x 38 mm, so the tip ends about 2300 mm, inside the 2438 mm table; the longest trays at other stations are clear of the table ends. Not checked against the cable chain, the end stops or a neighbouring board's clock.
- **NOT checked:** collisions (tray against the arm's folded rest pose, which sits in the same space ahead of the arm; against pieces during the swing), tray mass on the carriage (small), the wrist camera's view of the slots, and the gripper's drop clearance inside a cup.

**Hand-over flow for (B) (design, not implemented):** the tray rides with the carriage, so captured pieces must be handed to the opponent BEFORE the carriage hops to the next board; otherwise board 3's captures would be carried to board 4.
1. Capture: the arm lifts the captured piece off its square and puts it in the next free tray slot (nearest to the arm first), then makes its own move.
2. Before any hop (a carriage move to another board), if the tray is not empty: the arm goes to its rest pose (stock forward rest, relative to the base), and the robot **announces** at that board ("board N: please take the captured pieces from the tray" on the speaker or screen, and the clock light), then **waits**.
3. Wait for the opponent to confirm: press the clock button, or the wrist camera sees all slots empty. Re-announce every 30 s. The carriage does NOT hop until the tray is confirmed empty (so no other board's pieces get mixed in).
4. The tray is empty, the robot hops. The opponent's own captures (the robot's pieces) are lifted off by the human as in a normal game.
The cost is one short pause per board visit that had a capture; in a simul the opponent is standing at that board for their next move anyway.

**For the user to decide:** (A) orderly table slots work only on 2 of 8 boards (row 1 #3, row 2 #3) at this layout, so they cannot be the whole answer; (B) the carriage tray with the announce-and-wait hand-over works on all boards. No layout default changes until this is chosen.

### Graveyard with the sliding carriage (analysis, 2026-11-25; TIMES CORRECTED to the real 0.07 m/s carriage; kinematic reach, layout NOT final (see #345); nothing built; no layout default changed)

User: "ok maybe you can have the robot move along the slider then" (reading: the carriage slides ONLY to place a captured piece in its table slot; the move itself is made from the station). `scripts/graveyard_slide.py` (dibs 6939, 6978, 6981): the reach of a table cell is a function of its offset from the pan axis (pan within -114.9..+119.9 degrees, <= 15 degrees of tilt for a pawn AND a queen, TCP = table + grasp height), so a cell is reachable if SOME carriage position in 58-2288 mm reaches it; slots are orderly grids at pitch = widest base + 12 mm (or + 4 mm), 10 mm inside the table edge and 3 mm from boards and clocks, own-row side only, nearest the station first. Slide time: the layout's carriage limits are 0.07 m/s and 0.4 m/s^2 (the STS3215 + 60T GT2 loaded speed); times below that quote 0.5 m/s were WRONG and are corrected (2026-11-25): out and back = 2 x (distance / 0.07 + 0.175 s).

**Each board on its own: 16 slots on all 8 boards, slides up to about 300 mm** (board 6 needs 700 mm, in the far strip beyond board 7; boards 3, 5, 7 have 18, 18, 16 slots within 25-60 mm of the station; time out and back, at the real 0.07 m/s: 0.3-9 s, board 6 21 s). **But the boards SHARE the gaps** (each gap between boards is 130 mm wide and holds one clock; a board's left gap is its neighbour's right gap), so the independent answer double-counts. **Allocated jointly (greedy, boards with the big piece sets first), at the +12 mm pitch:**

| Board | slots (16 needed) | where, and the longest slide |
|---|---|---|
| row 1 #0 (55 mm stand-in) | 12 | the gap to its right (8, 287 mm) and a second gap (4, 777 mm) |
| row 1 #1 | 8 | two gaps further right (4 + 4, up to 727 mm) |
| row 1 #2 | 12 (16 at the +4 mm pitch) | gaps 2 and 3 steps away (up to 732 mm) |
| row 1 #3 | 4 (0 at +4 mm) | what is left at the +x end (242 mm) |
| row 2 #0 (57 mm, trimmed) | 16 | left margin (8, 73 mm) + right gap (8, 297 mm) |
| row 2 #1 | 18 | right gap (3 x 6, 367 mm) |
| row 2 #2 | 16 | the far strip beyond board 7, 703 mm slide, 3.8 s out and back |
| row 2 #3 | 16 | right of the board (166 mm) |

- **Row 1 comes up short** (4 to 12 slots on four boards) because its four boards compete for the same three gaps and the table's ends; row 2 (more free table beyond its far edges) mostly fits. The slides that reach a neighbour's gap are 300-780 mm: 2-4 s out and back per capture plus the pick and place, and the arm carries the piece across another board's gap and clock.
- **Opponent's room:** the strip between a board's far edge and the table edge is 64-65 mm deep on boards 0, 1, 4 (no room for a slot grid there at all), 81-195 mm on the others; after the robot's grids, 0-60 pitch-slots remain in those strips for the pieces the opponent captures (0 on the boards with the shallow strip).
- **Caveats:** greedy allocation, not optimal; edge margins of 3 mm to boards and clocks are NOT a planner-validated clearance (jaws need more); the carry across a clock gap is not checked; kinematic only. The sim capture flow and its tests come next.

**Decision-ready numbers for the graveyard (2026-11-25; analysis; nothing built into a default).**
1. **Balanced (max-min) allocation, 17 slots wanted** (`scripts/graveyard_balanced.py`, dibs 6989: water-filling with 10 random restarts, a heuristic for max-min, not a proven optimum; area upper bound printed in the JSON). Slots per board 0..7 and the longest slide (out-and-back time):
   - widest base + 12 mm pitch: **[8, 8, 13, 17, 12, 17, 17, 17]**, minimum **8**, total 109; longest slides 287, 287, 792, 292, 747, 73, 593, 236 mm (8.5, 8.5, 23.0, 8.7, 21.7, 2.4, 17.3, 7.1 s at the real 0.07 m/s);
   - widest base + 4 mm pitch: **[9, 16, 17, 17, 14, 17, 17, 17]**, minimum **9**, total 124; longest slides 217, 407, 772, 192, 787, 53, 653, 4 mm (6.5, 12.0, 22.4, 5.8, 22.8, 1.8, 19.0, 0.4 s at 0.07 m/s).
   Row 1 #0 cannot get more than 8-9 whatever the balance: the cells it can use (its right gap, the only gap within sensible slide) hold about 9 slots at most.
2. **How many slots a game needs** (`scripts/capture_stats.py` on 120,000 real Lichess rated games, January 2013 open database, captures counted from the SAN, en passant and promotion captures included; online games of all strengths, so over-the-board club games may differ). Captures by one side, games of 10+ moves each (114,357 games): winning side median **9**, 90th percentile **14**, 99th **15**; both sides median **8**, 90th 13, 99th 15 (max 15). P(captures > c), both sides / winning side: c = 6: 66% / 71%; 8: 44% / 51%; 10: 26% / 32%; 12: 13% / 17%; 14: 4.0% / 6.1%; 15: 0. With two of the slots being the spare queens (a single robot), the capture capacity is slots minus 2: **8 slots (capacity 6) overflow 66% of games, 10 slots 44%, 12 slots (capacity 10) 26%, 16 slots (capacity 14) 4.0%, 17 slots never.**
3. **Option (a), widening row 1's gaps** (analytic, from the layout: each gap holds one clock at the rail end, leaving about 275 mm of reachable length; 4 rows of 55 mm pieces): for the three big-set boards (row 1 #0, #1, #2) **12 slots need a gap of 170 mm (3 columns x 4 rows), i.e. +40 mm each; 16 slots need 225 mm (4 x 4), +95 mm each**; board #3's small set already fits in 130 mm. Three gaps widen, so the table grows by about **+120 mm (12 slots, to 2.56 m) or +285 mm (16 slots, to 2.72 m)** against the 2.44 m (8 ft) sheet, and the beams and the carriage travel grow by the same amount (the 2.72 m table is still under a 9 ft sheet). Row 2 is not priced here.
4. **Promotion:** the robot takes its own promotion queen from its spare slot 0; for the opponent's promotion the robot asks the opponent to take the spare queen from slot 1 (a request, for now).

Caveats: kinematic reach only (no collision with pieces, the board, the clock or the carriage plate), 10 mm search grid, slots on the board's own row side only, axis-aligned grids only, the wrist camera's view not considered.

## 12. BOM (Amazon, US, plus Home Depot) for the variants

**Verification status.** Amazon returns HTTP 503 to page fetches here, so no price could be read. What was verified on 2026-11-22/23: each URL below appeared in Amazon (or retailer) search results with the quoted title (listing title and ASIN seen). URLs are plain `/dp/ASIN`, no affiliate tag. Seller descriptions are the sellers' claims. **The "est. USD" column is MY GUESS at current prices, not a checked price** (the strut's $35.57 and the table prices are Home Depot listing snapshots). Quantities are for R (recommended); the right-hand columns give B and B- (section Start here). Totals from `ik_chess/scripts/simul_rail_cost.py`: **R about $1,311 without tables, $1,401 with two Craigslist tables, $1,611 with two new tables; B about $829 / $919 / $1,129; B- about $633 / $723 / $933.**

| # | item | title as listed | ASIN / URL | qty R / B / B- | est. USD each | notes / flags |
|---|---|---|---|---|---|---|
| 1 | MGN15 rail 1500 mm + 1 MGN15H block, kit | "SUOFEILAIMU 15mm Linear Guide MGN15 1500mm Linear Rail Way + MGN15H Long Linear Carriage..." | B09KRJP69G, https://www.amazon.com/SUOFEILAIMU-Linear-1500mm-MGN15H-Carriage/dp/B09KRJP69G | 6 / 4 / 2 | 70 | R: 2 lines x 3 pieces = 4.5 m; unbranded; listing weight looks wrong; alt B09P4L9TW6 https://www.amazon.com/JUN-STORE-Linear-1500mm-Carriage-SENMIAO-TH/dp/B09P4L9TW6 |
| 2 | 4080 T-slot, 1500 mm | "4080 Aluminum Extrusion T Slot with 1 Closed Faced Side 1500mm ... (Kwweeoo)" | B0CSG9CHKF, https://www.amazon.com/Aluminum-Extrusion-Extruded-European-Kwweeoo/dp/B0CSG9CHKF | 4 / 2 / 2 | 35 | 6063-T5 per listing; slot width and section data (Ix) not stated: check; **the "closed face" side must be the underside** so both top slots are open |
| 3 | **Superstrut ZA12HS10EG, 1-5/8 in 12 ga half-slot strut, 10 ft** (cross-bars) | "Superstrut 10 ft. 12-Gauge Half-Slotted Metal Framing Strut Channel, Silver Galvanized, ZA12HS10EG" | https://www.homedepot.com/p/Superstrut-10-ft-12-Gauge-Half-Slotted-Metal-Framing-Strut-Channel-Silver-Galvanized-ZA12HS10EG/202714274 | 3 / 3 / 3 | 35.57 (snapshot) | R: 4 bars of 762 mm per stick; B: 2 bars of 1.52 m per stick; the Home Depot page showed no stock at the store checked: check; saw (hacksaw/angle grinder) and deburr |
| 4 | M8 T-nut + bolt hardware kit (and M3 T-nuts for the rails) | "BLCCLOY 120Pcs 4040 Aluminum Extrusion Hardware Kit - M8 T Slot Nuts & Bolts..." | B0FPFKV5M4, https://www.amazon.com/BLCCLOY-120Pcs-Aluminum-Extrusion-Hardware/dp/B0FPFKV5M4 | 1 / 1 / 1 | 30 | M3 T-nuts (about 120 for 4 rails x 4.5 m / 40 mm pitch) are a second item, not searched; M8 fender washers for the strut |
| 5 | M8 levelling feet, 8 pack | "8pcs M8 Adjustable Rubber Furniture Levelers Screw in Threaded Furniture Legs Leveling Feet..." | B0BKF4V2KF, https://www.amazon.com/Adjustable-Furniture-Adjustable-M8-Protector/dp/B0BKF4V2KF | 3 / 2 / 2 | 10 | 2 per cross-bar (20 for R); studs through the strut's lower face; load ratings in listings vary 10x |
| 6 | **4 in C-clamp, 2 pack** | "4 Inch C-Clamp Set, Heavy Duty Steel C Clamp ... (2PCS)" | B09M7DJR3H, https://www.amazon.com/C-Clamp-Industrial-Strength-Woodworking-Building/dp/B09M7DJR3H | 9 / 4 / 2 packs | 18 | R 20 clamps (the user owns 2), B 10, B- 5; 4 in jaw opening, 2 in throat per listing; alt B098QFWS3D https://www.amazon.com/CEE-Woodworking-Industrial-Strength-Household/dp/B098QFWS3D ; the user's own clamps must open at least 85 mm (strut 41 + lip 38 + pad) |
| 7 | 6061 plate 1/4 in, 12 x 12 in | "1/4" x 12" x 12" Aluminum Plate, 6061 Aluminum" | B08Z8DYVWL, https://www.amazon.com/12-Aluminum-Plate-6061/dp/B08Z8DYVWL | 1 / 0 / 0 | 30 | carriage plate 300 x 155 mm (fits 305 x 305); B and B- use an 18 mm plywood plate instead (about $10) |
| 8 | NEMA17 stepper 59 N.cm 2 A | "DOLUNTO 3PCS Nema17 Stepper Motor 48mm 17HS19-2004S1 Motor 59Ncm..." | B0B76CKYW2, https://www.amazon.com/DOLUNTO-Nema17-Stepper-17HS19-2004S1-Printer/dp/B0B76CKYW2 | 1 pack of 3 | 25 | specs are seller claims |
| 9 | controller with TMC2209 | "BIGTREETECH SKR Mini E3 V3.0 32 Bit Control Board Integrated TMC2209 UART Stepper Driver Supports Marlin/Klipper..." | B0DFH6HDJ4, https://www.amazon.com/BIGTREETECH-Integrated-Supports-Compatible-Motherboard/dp/B0DFH6HDJ4 | 1 | 35 | one result says V2.0 in its body: check the revision |
| 10 | GT2 20T drive pulley, 5 mm bore | "10pcs 20 Teeth 2GT Timing Pulley 20T, Bore=5mm, for Width=6mm 2GT Timing Belt..." | B0G49YW1V3, https://www.amazon.com/Timing-Pulley-20Teeth-Accurate-Diameter/dp/B0G49YW1V3 | 1 pack | 10 | |
| 11 | GT2 20T idlers | "Onyehn 10Pcs GT2 Idler Timing Pulley 20T 5mm Bore for 6mm Belt 3D Printer" | B07J4JC2N7, https://www.amazon.com/Onyehn-Timing-Bearing-Suitable-Printer/dp/B07J4JC2N7 | 1 pack | 10 | |
| 12 | GT2 6 mm belt, 5 m kit | "1Set Aluminium GT2 20T Idler with 5M 2GT Timing Belt 6MM Kit 20 Tooth Idler Pulley Bore 5mm..." | B0GWSJQR6L, https://www.amazon.com/Aluminium-Idler-Timing-Tooth-Pulley/dp/B0GWSJQR6L | 2 / 1 / 1 | 15 | R needs about 4.9 m of belt plus the path on the carriage: two kits (belts cannot be joined: use one belt, the second is a spare); kit contents unclear |
| 13 | KW12-3 limit switches | "HiLetgo 10pcs Micro Limit Switch KW12-3 AC 250V 5A SPDT 1NO 1NC..." | B07X142VGC, https://www.amazon.com/HiLetgo-KW12-3-Roller-Switch-Normally/dp/B07X142VGC | 1 pack | 8 | |
| 14 | drag chain 15 x 30 mm, 1 m | "uxcell Drag Chain Cable Carrier Open Type with End Connectors 15X30mm 1 Meter Plastic..." | B07M7WNHPF, https://www.amazon.com/uxcell-Carrier-Connectors-Electrical-Machines/dp/B07M7WNHPF | 3 / 2 / 2 | 12 | another uxcell listing of the same size says it cannot be opened: check "openable" |
| 15 | 24 V 10 A supply | "ALITOVE DC 24V 10A 240W Power Supply Adapter ..." | B078RYWZMH, https://www.amazon.com/ALITOVE-Transformer-Universal-Regulated-Switching/dp/B078RYWZMH | 1 | 25 | mains: fuse and cover |
| 16 | USB 3.0 optical extension, 10 m (R) | "10m Fiber Optical USB 3.0 Extension Cable, Male to Female ... (FIBBR)" | B07BW91RHZ, https://www.amazon.com/FIBBR-Female-Active-Extension-Optical/dp/B07BW91RHZ | 1 / 0 / 0 | 55 | **open issue: bend radius in a drag chain**; alt 15 m Lindy active B07988PYBP https://www.amazon.com/LINDY-43099-Active-Extension-Cable/dp/B07988PYBP |
| 16b | USB 2.0 active repeater cable, 10 m (B, B-) | not searched | not sourced | 0 / 1 / 1 | 15 | only if the wrist camera is USB 2.0 (unverified); not searched |
| 17 | empty 25 lb sandbag (ballast) | "25 lb Sand Bag (Empty)" | B00PHXNPIY, https://www.amazon.com/25-lb-Sand-Bag-Empty/dp/B00PHXNPIY | 2 / 0 / 0 | 20 incl. sand | one per table (R); alt woven 12 x 20 in 3 pack B0GPH39NMR https://www.amazon.com/Sandbags-Polypropylene-Protection-Fillable-Control/dp/B0GPH39NMR |
| 18 | rubber leg pads; aluminium angle 40 x 40 x 4.5 m (chain shelf, bracket) or plywood shelf; M3/M5/M8 screws; cable ties; fuses | not sourced | not sourced | as needed | 115 / 70 / 50 | hardware store; not searched |
| 19 | PLA printed parts (6) | printed on the X1C or MK3S+ | `hardware/simul_rail/stl/` | 1 set | 3 | belt clamps x2, idler brackets x2, motor mount, end-stop flags x2 |
| 20 | **two 8 ft folding tables** (section 3b) | Lifetime 8 ft commercial folding table 22980 | https://www.homedepot.com/p/Lifetime-8-Foot-White-Granite-Plastic-Folding-Table-Commercial-22980/322437114 | 2 | 150 new / 45 Craigslist | listing snapshots $150-239 each; Craigslist $40-50 |

**Totals (guesses): R $1,311 + tables; B $829 + tables; B- $633 + tables.** With two Craigslist tables ($90): **R $1,401, B $919, B- $723.** The flat bar of the earlier draft (13 pieces, about $455) is gone; the strut costs $107.

## 13. What I need from the user

1. **Approved (2026-11-23): lean B-wood.** The remaining gate is the wheel bench test (3h); you do it, then send the dot shift. Clocks are not open (you own them; excluded from cost). Nothing has been bought, printed or cut.
2. **The tables** (the user asked me to find them): recommended two Lifetime 8 ft 22980 new (about $280-480), or two used 8 ft folding tables from Craigslist (the Dublin $50 Lifetime and the Campbell $40 Parker are live today). A table with a different height or a hinged middle is workable but changes the numbers by little.
3. **Their own C-clamps:** jaw opening at least 65 mm (the stock-arm mount uses two clamps the user already owns).

### Far-corner tilt and put-down lean: what the literature says (2026-12-02; layout NOT final, see #345; no default changed)

Facts from our runs (stiff pads, friction 0.8, dx -170; #345): the put-down tilt the planner needs is 0 deg below about 500 mm from the pan axis, 8 deg at 579-583 mm and 15 deg at 612-616 mm; at dy -15 the released pawn then leans 15-17 deg on the fixed jaw body with its base 3 mm off the board (a8 on the 57 mm board, h8 on board 4); with the stiff pads the retreat moves it 0-1.7 mm.
Sources I opened and checked (what each actually says):
- **Kreis, Menon, Adinarayan, de Heuvel, Bennewitz, "Reactive Correction of Object Placement Errors for Robotic Arrangement Tasks", arXiv:2302.07795 (2023).** Section on placement errors (text read): a *friction error* (the object sticks to one finger), a *release error* ("it is a common practice ... to drop the object a few millimeters above the desired placement position which potentially leads to pose errors") and a *tilting error* (an irregular bottom changes the pose when the gripper opens; it can tip over). Their remedy: detect the misplaced object and correct it by pushing it with the arm (UR5, Robotiq two-finger gripper, millimetre accuracy). Applies: our post-open kick and lean are their release/tilting/friction errors; a short drop before opening is a known cause of pose error, so it is counter-indicated. Cost to test: a push-correction primitive after the put-down (new motion, about 1-2 days with release_diag as the harness); we already have the re-plan of #338/#374, which is a different remedy.
- **Viam, "Place an object" (docs.viam.com/motion-planning/move-an-arm/place-an-object/), engineering documentation, not a paper.** Says: keep the object level on the way down (an orientation constraint with a 3 to 5 degree tolerance for the descent), release, then retreat straight up with the same x and y as the place pose, because lateral motion in the retreat can catch the object. Applies: our far corners need 8-15 deg, beyond that guidance; the straight-up retreat is what #325 does. Cost to test: capping the tilt at 5 deg is one setting (`Skills.tilts`) and the price is the far ranks: our put-down tilt is 0 deg up to about 500 mm and 8 deg at 580 mm, so a 5 deg cap would remove the squares beyond somewhere between 500 and 580 mm (the exact boundary is not measured; to be run).
- **Zacharias, Borst, Hirzinger, "Capturing robot workspace structure: representing robot capabilities", IROS 2007, pp. 3229-3236, DOI 10.1109/IROS.2007.4399105** (bibliographic record checked; I did not open the full text). The reachability/capability map: what an arm can reach depends on the orientation, with directional structure in regions of the workspace. Applies: our far corner is exactly such a boundary (reachable only with a tilted approach). Our reach maps (`reach_edges.py`, `station_sweep.py`) are this method; what they lack is the orientation index per square, which the put-down tilt column of `release_diag.py` now gives.
- **Vahrenkamp, Asfour, Dillmann, "Robot placement based on reachability inversion", ICRA 2013, pp. 1970-1975, DOI 10.1109/ICRA.2013.6630839** (full text read): inverts the reachability distribution to find base poses for a target; the base pose searched is 2D position plus 1D orientation (yaw), not base height. Applies: choosing the station per board is this problem; the base height is not covered, so the raised-base runs (+20 and +40 mm, #345) are our own test. Cost: none beyond those runs.
Not found (searched, nothing I could verify): a source for wrist-pitch compensation of far reach, for a tilt-aware release that opens on the side away from the lean, or for base-height-versus-reach trade-offs of a small arm on a rail. Those three stay our own design questions. Candidate costs in our terms: a release that rotates the jaw axis (yaw heading) to avoid the lean contact is a ranking change in the put-down planner, testable with `release_diag.py` (lean and base height columns) at the far corners; a lower grasp was tested and does not help (#345, 5 mm lower).
Search results I did not use because the pages did not support them: the claim that arXiv:2611.12676 (a VLA chess study) reports arm posture across the board, and Gambit (Matuszek et al., ICRA 2011, pp. 4291-4297: only the bibliographic record checked, its PDF would not open).
