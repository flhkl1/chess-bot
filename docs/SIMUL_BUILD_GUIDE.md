---
title: "Simul chess system: build guide (10 ft table, one long arm on a rail)"
---

# Simul chess system: build guide, DRAFT 2026-12-08

**Status: nothing here has been built, printed, bought or tested.** Every stiffness number is an estimate from textbook formulas. Parts marked **NOT SPECIFIED** are not in any source document and must be decided at the table. This guide is for the user's own build; software for the rail is still draft (section 8).

**What it is:** one long SO-101 arm on a plywood platform that rides two uncut 10 ft EMT tubes down the middle of a 10 ft x 4 ft table, between two rows of 4 chess boards (8 games). Two stereo camera pairs and a Raspberry Pi ride on the platform. The platform parks at each board's station for the arm's own moves and slides only for tight squares and captures.

**Decisions already made by the user (not re-opened here):**

- "yes 10ft table" (12-05): a 3048 x 1219 mm top, two UNCUT 10 ft 3/4 in EMT tubes.
- Rail option D, EMT conduit with 608 skate-bearing trucks (the MPCNC pattern), chosen over E (angles in the top) because E needs steel cutting.
- "yes let's go for the robot version" (12-05): nailed 2x4 frame, OSB top, stringers under the tubes, knee braces.
- "It should be really simple. We just need some wheels and a platform (wood) and stability into our table" (mechanism budget $50 to $100, 12-05).
- Cameras ride on the platform (12-04): two stereo pairs, one facing each board row, behind the arm. You own a Raspberry Pi and 2 cameras (1 overhead, 1 side): buy 2 more of the same models. The Pi goes on or inside the platform.
- The arm base bolts to the platform with 4 x M5 (no clamps). Its top is exactly 62 mm above the table: all reach evidence assumes this.
- The platform parks at each board's station for the arm's moves; slides only for tight squares and captures (12-05).

**Sources** (read from git, not re-measured): `docs/SIMUL_TABLE_BUILD.md` section 7 on branch `railctl-overhang` (PR #512, open, not on main), called **S7** below; `docs/SIMUL_RAIL_OPTION_D.md` rev 2 (**D**); `docs/SIMUL_RAIL_OPTION_C.md` (**C**: camera mast, Pi); `docs/SIMUL_RAIL_BUILD.md` (**A**: the option A manual, pages 3.1, 5.4, 6.5, 7.1 to 7.3); `docs/SIMUL_CHARUCO.md` (**CH**, PR #482); `hardware/simul_rail/stl_d/parts_check_d.json` (**PC**); `hardware/simul_rail/manual/option_d_parts.py` (**OP**); `ik_chess/ik_chess/rail_stops.py` (**RS**, PR #481); issue #345 and PR #512.

## The drawings

![A. Whole system from above: top surface and frame (to scale)](simul_build/a_overview_plan.png)

*Sheet A.* Top view of the table (boards, ChArUco panels, tubes, saddles, stops, platform at both ends) and the frame under it. Numbers from S7 7.1, RS, D, CH.

![B1. Cross-section at a truck](simul_build/b1_cross_section.png)

*Sheet B1.* Section across the table at a truck: top, saddle, tube, truck, plank, arm base at 62. The red warning is derived from the numbers: read it before drilling the plank.

![B2. Side view of the platform, mast, cameras, Pi](simul_build/b2_side_view.png)

*Sheet B2.* Side view with the camera mast (z 700), the Pi, the servo cradle and the arm base.

![C. Carriage detail from above](simul_build/c_carriage_plan.png)

*Sheet C.* The plank with 4 tower slots, the trucks, the base bolts, the servo, the mast and the cameras. Red marks conflicts found by checking the sources against each other.

![D. Wiring diagram](simul_build/d_wiring.png)

*Sheet D.* Power and data. Orange tags mark what no source specifies.

**No 3D renders.** The repo's sim scene (`layout_Bwood_lean.json`) models the superseded 8 ft table with V-wheel beams; it has no option D trucks, tubes or 10 ft table, and building one is not a 30 minute job. Skipped.

## 0. Order now (online parts, ship times matter)

Prices are the listings read on 12-05 (S7 7.4, `shopper/final_list.md`). Order links are those listings.

| Part | Qty | Price | Link |
|---|---|---|---|
| 608-2RS bearings, 2 x "20 Pcs 608 2RS" (40 pieces; 26 are needed, S7 says 30 with spares) | 2 packs | $17.98 total | https://www.ebay.com/itm/800360611429 (alt: 30 pieces $19.25, https://www.ebay.com/itm/304929606084) |
| STS3215 servo, Seeed 30KG serial (carriage drive, ID 7) | 1 | $22.00 + shipping at checkout | https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html (alt eBay $42.99 + $7.99: https://www.ebay.com/itm/277573408603) |
| GT2 belt 6 mm, FULARR 5 M (5 pulleys bundled) | 1 | $31.99 | https://www.ebay.com/itm/237169384020 |
| Hillman M3-0.5 x 8 button head, 25 pk (#44455); M3 x 10 button head, 20 pk (#44456); Everbilt M3 lock nut, 4 pc (#837221, may be in stock at the store) | 1 each | $8.30, $5.98, $1.95 (+ tax) | Home Depot, SHIP TO STORE (arrive about Dec 10 to 11), order now |
| 2 more cameras, the same models as your overhead and side cameras | 2 | **CHECK** (model not recorded: note it, #400 section H) | NOT SPECIFIED |
| Powered USB 3 hub, 5 V buck for the Pi, SD card, cooler | | **CHECK** (C gives estimates only; no listing read) | NOT SPECIFIED |
| Camera mast: 25 x 25 x 1.5 steel tube about 0.64 m, cross arm, 2 camera bars, bracket | | **CHECK** (C estimates; no listing; no saw is on any list: see open questions) | NOT SPECIFIED |
| 12 V wire pair for the cable loop, 3-pin servo cable | | **CHECK** (S7 7.4: no real 3 m servo cable listing found; "use the arm's spare cable"). The wire gauge is open: see Inconsistencies. | NOT SPECIFIED |
| Print supplies for ChArUco: matte paper, spray adhesive, matte laminate | | CH quotes search-snippet prices only: **CHECK** | |

Online total read so far: bearings $17.98 + servo $22.00 + belt $31.99 = **$71.97**, plus servo shipping. Ordered items not on this list (cameras, hub, buck, mast, wire) have **no price read: CHECK**.

## 0. Print now

Your kit is **PLA on an X1C (256 x 256 bed)**. D recommends **PETG for the trucks**: PLA creeps under the bearing preload. If you have PETG, use it for trucks only, otherwise print PLA and re-check the preload after 24 h (bench test 5). D's settings: 5 perimeters, 40 % infill, trucks 60 %. Files are in `hardware/simul_rail/stl_d/` (PC: all fit the X1C and the MK3S+ bed, all watertight).

| File | Qty | Size (mm) | Grams (D) | Hours |
|---|---|---|---|---|
| `truck.stl` | 4 (print **1 first**) | 64 x 68 x 69 | about 115 each | NOT KNOWN: slice it (PC has volume only) |
| `tube_saddle.stl` | 16 (8 per tube, S7 7.1) | 40 x 13 x 20 | about 9 each | NOT KNOWN |
| `end_stop.stl` | 2 | 30 x 50 x 32 | not given (solid volume 35.6 cm3) | NOT KNOWN |
| `pulley60_hub.stl` | 1 | 42 x 42 x 12 | not given (solid 10.2 cm3) | NOT KNOWN |
| `hardware/simul_rail/stl/servo_cradle.stl` | 1 | 60 x 38 x 21 | not given | NOT KNOWN |
| shim rings, about 20 x 5 mm, thickness from your plywood | 8 | | | print to fit |
| belt clamps, idler brackets (`hardware/simul_rail/stl/belt_clamp.stl` x2, `idler_bracket.stl` x2): option A parts; D lists clamps and idlers but no D files for them | 2 + 2 | | | fit with D NOT CHECKED |

D's total PLA estimate: about 650 g. The grams are D's estimates, the hours are not in any source.

**Placeholders. Do not trust these two until a test print:**

- The **pulley's horn bolt pattern** (4 x M3) and the **servo cradle's pocket and holes** are PLACEHOLDERS (#400). Print a **10-tooth strip** of the pulley first and try the belt on it. Measure the real servo horn.
- The truck is a second-revision geometry never printed: windows, axle slots and screw holes are estimates. Print one, fit 6 bearings and the bolts before printing the other three.

## 1. Store trip (Home Depot Emeryville #627, 3838 Hollis St)

**Phone checklist (public, do not edit):** https://claude.ai/artifact/HfoH18WwDkQQeSCCprjCJS

Walking order by aisle. Prices are S7 7.2 (read 12-05); the total includes tax.

| Aisle / bay | Item | Model # / Internet # / SKU | Qty | Unit | Line |
|---|---|---|---|---|---|
| 09 / EC1 | Gorilla 0.85 fl oz epoxy (5 min) | 42001 / 100670610 / 757442 | 1 | $5.98 | $5.98 |
| 18 / 013 | Diablo 1-1/2 x 6 in spade bit | DSP2170 / 312953378 / 1005269769 | 1 | $7.97 | $7.97 |
| 20 / 007 | Everbilt M5-0.8 x 40 mm pan head screw, 2 pc | 836611 / 321071559 / 1008004698 | 4 | $1.95 | $7.80 |
| 20 / (ask) | Everbilt M5 stainless flat washer, 4 pc | 864408 | 2 | $2.97 | $5.94 |
| 20 / 008 | Grip-Rite 10d vinyl-coated common nails, 1 lb (the tile does not give the count; the table needs about 170 nails, so 3 boxes of about 60: **check the count on the box**, buy a 4th if under 57) | 10CTDC1 / 100159571 / 332577 | 3 | $7.37 | $22.11 |
| 20 / 011 | Everbilt #8 x 1-1/2 in bugle screws, 50 pk (32 needed) | 802682 / 204283332 / 157687 | 1 | $6.87 | $6.87 |
| 20 / 017 | Everbilt 5/16-18 nylon lock nut, 15 pk | 802622 / 204325605 / 141879 | 2 | $4.57 | $9.14 |
| 20 / 019 | Everbilt 5/16-18 x 1 in hex bolt, 50 pk (1 in stock) | 800710 / 204281546 / 504645 | 1 | $11.98 | $11.98 |
| 22 / 001 | 2x4x92-1/4 in #2 premium fir, hand-picked straight | 00418 / 302284244 / 603503 | **14** | $3.65 | $51.10 |
| 22 / EC1 | OSB 7/16 4x8, whole, flat | 386081 / 202106230 / 386081 | **2** | $13.63 | $27.26 |
| 27 / 003 | ProWood 23/32 in 2 x 2 ft sanded plywood panel (the plank) | 109121 / 202093835 / 300950 | 1 | $15.98 | $15.98 |
| 45 / 003 | Wheatland 3/4 in x 10 ft EMT, no couplings, **not cut** | 0550110000 / 202068040 / 203114 | 2 | $14.84 | $29.68 |
| | **Subtotal / tax 10.5 % / total** | | | | **$201.81 / $21.19 / $223.00** |

Optional (skip if you own it): sanding sheets $6.98, Titebond 5063 $3.98, HDX 24 in bungee $3.28, Stanley 48 in level $14.97 (the level is your straightedge for the rail strips), total $29.21 + tax. **CHECK IN STORE (not priced):** a handsaw, only if the store refuses the 6 in plank rip or the 12 in OSB strips; 10 ft 2x4s (would replace the rail piece-and-sister joint; re-add the list if you swap).

**Whole build as S7 states it:** $223.00 (Home Depot, tax in) + $71.97 (online) + $19.00 (truck) = **$313.97**, plus optional $32.28, M3 screws $15.78, servo shipping, and everything marked CHECK in this guide (cameras, hub, buck, mast, wire).

**Truck rental:** Emeryville Rental Center #627, (510) 450-8418. 10' flatbed T250, **$19.00 per 75 min**. Carries the two 10 ft tubes, the 2 OSB sheets and the 92-1/4 in boards. Age 21+, license, insurance proof, credit card, refuel before return (`shopping_list.md`). Ask for the cuts before renting, or rent after: 75 minutes must not be spent at the saw.

### Cut list (ask the associate: 42 stud cuts exceed a courtesy allowance; straight crosscuts, kerf 1/8 in)

| Board (#00418) | Cuts | Result |
|---|---|---|
| 1, 2 | none | the two rails, 92-1/4 in |
| 3 | 24, 24, 21, 21 in | 2 rail extensions + 2 sister boards |
| 4, 5, 6, 7 | 44-3/4 then 44-3/4 (2 cuts each = 8) | 8 joists |
| 8 | 44-3/4, then 4 x 7-7/8 (5 cuts) | the 9th joist + 4 end stringer blocks |
| 9, 10 | 6 x 14-1/2 in each (12 cuts) | 12 interior stringer blocks |
| 11 | 29-1/2 x 3 | 3 legs |
| 12 | 29-1/2, then 4 x 15 | 1 leg + 4 knee braces |
| 13 | 4 x 15 | the 4 along-the-rail braces |
| 14 | 29-1/2 x 2 | the 2 middle legs |
| OSB sheet 1 | none | |
| OSB sheet 2 | 12 in, then 12 in more | the 2 end strips 12 x 48 in (the 72 in rest is spare; 12 in is at the usual minimum cut: ask) |
| Plywood 2 x 2 ft | 17-3/4 in off, then a 6 in rip | the plank 17-3/4 x 6 in (= 450 x 150 mm); the rip is under the 12 in minimum: ask, else cut at home |

At home: nothing on the tubes (uncut; deburr the ends with the sanding sheet). Keep the **receipt for the tubes** (see section 3).

## 2. Build the table

Build upside down on a flat floor. Positions along the table from one end, x = 0 at the top's end (sheet A). The frame is 116-1/4 x 47-3/4 in; the top is 120 in, so it overhangs 47.6 mm each end.

1. **Rails (long members):** two 92-1/4 in boards, each continued by a 24 in piece, with a 21 in sister board nailed across the joint (10-1/2 in each side), 6 nails per side: 116-1/4 in. S7 says the joint is "butted on a joist". With S7's joist positions the 92-1/4 in board ends 1-3/8 in past the edge of the joist at 90-1/8 in: see Inconsistencies, and decide the joint on the floor.
2. **Joists:** 9 pieces 44-3/4 in on edge between the rails: 2 at the ends, 7 at 10-1/8, 26-1/8, 42-1/8, 58-1/8, 74-1/8, 90-1/8, 106-1/8 in from the frame end (16 in pitch). In table x (mm): 305, 711, 1118, 1524, 1930, 2337, 2743 (derived).
3. **Stringer blocks** under the tube lines (y = +-41 mm): 8 per line, 6 of 14-1/2 in and 2 of 7-7/8 in, on edge between the joists, tops flush with the rails. Pre-drill 3 mm where saddle screws will land, so they do not split the edge.
4. **Legs:** 4 corner legs 29-1/2 in in the inside corners (wide face against the rail) + **2 middle legs** under the long rails at the centre (a 116 in rail sags about 3 mm without them, about 0.2 mm with them: estimate). **8 knee braces**, 15 in: 4 across (leg to end joist, about 45 degrees) and 4 along. Attachment points of the 4 along-rail braces are NOT SPECIFIED in S7 or the 8 ft doc.
5. **Flip, top:** the 4x8 OSB sheet in the middle plus two 12 x 48 in strips, one per end. Seams 12 in from each end, each over a joist (x = 305 and 2743). Nail sheet edges 3/8 in in, every 6 in. Check flatness of the two rail strips (y = +-41) with the straightedge: flat to 1 mm; sand or shim if not. A saddle screw must not sit across a seam.
6. **Racking test (before any rail part goes on):** push a long side with 50 N (a 5 kg weight over a pulley or a spring scale), dial indicator on the top: **0.5 mm or less along and across**, and **1 mm or less sag** at mid-span under 100 N on the middle of the top. S7's estimate for this table: 0.1 mm along, 0.5 mm across, about 14 Hz along and 6 Hz across (scaled by hand, not re-run). If it fails: add 2 more 15 in braces from the 33 in left on board 14 and glue the joints (Titebond, optional list).

## 3. Bench test the truck on 1 m of tube (before bonding anything)

D's rule: do not go on until the truck passes. You need the truck, 6 bearings, 6 axles, 2 saddles, a plywood scrap (the real plank works), a dial indicator, a luggage scale or a 2 kg weight, and a 0.5 m stick. **Dial indicator, luggage scale: not on any shopping list: CHECK.**

**Without cutting a tube:** S7 keeps both 10 ft tubes uncut so they can be returned if the test fails (section 9). D's bench test used "1 m of the conduit cut from a 10 ft piece you will use anyway": do NOT do that. Instead lay one **whole** tube on 2 saddles 600 mm apart near its end, truck on the tube, and **do not bond it** (hold it with clamps or tape). Do tests 1 to 4 that way.

**Test 5 is the conflict.** It bonds the tube, runs 20 passes, parks 24 h under preload and pulls the tube up with 30 N. That can groove or glue the tube, which may make it unreturnable. Options (this is yours to choose, see open questions): do 5 on a tube you will keep anyway and decide on IMC from tests 1 to 4 alone; or buy a third tube (S7 7.2 price $14.84, before tax) as the sacrificial test tube.

| Test | How | Expected (estimate) | Go |
|---|---|---|---|
| 1. Rolling | pull the truck with the scale along 1 m | 2 to 5 N, smooth | under 8 N, no catch at the saddles |
| 2. Rattle | 2 N up and down at the end of a 0.5 m lever, dial at the tip | under 0.3 mm | under 0.3 mm (set the preload screws, firm finger push) |
| 3. Vertical stiffness | 20 N straight down on the truck, dial on the plywood | 14 to 40 um | under 80 um (at least 0.25 N/um) |
| 4. Tip, 10 N.m | 20 N at 0.5 m on the lever along the tube, dial at the tip | about 58 mrad for one truck | under 100 mrad |
| 5. Dent, creep, bond | 20 passes on one spot, park 24 h with preload, re-test 1 and 3, run a fingernail across the track, pull the tube up at a saddle with 30 N | shiny track 1 to 2 mm wide that stops growing; push and k within 15 % | no groove you can feel, preload within 15 %, bond holds 30 N |

If 3 or 5 fail: return the two tubes (receipt, uncut) and switch to 3/4 in rigid or IMC conduit (OD 26.7, wall about 2.3, 4 times stiffer per truck; the truck file takes `TUBE_OD`). **The IMC item and price were not read: CHECK IN STORE.**

**5/16 bolt check, do it with the first print:** a 5/16 in bolt is 7.94 mm, so it passes the truck's 8.4 mm axle slot and a 608's 8.0 mm bore (more slop than M8: 0.06 mm). But D sized the M8 x 25 head and nut to fit: the counterbore is 12.8 x 15 mm (OP) and the nut and thread end must stay inside 34 mm half-width (D's fit check: 33.5 mm, 0.5 mm to spare, PC). A 5/16 x 1 in bolt is 0.4 mm longer, and a 5/16 nylon-insert nut is taller than an M8 one (about 0.7 mm: general size, not from a listing). That may touch the 34 mm limit. Try one bolt and nut in the first printed truck before buying anything else; if it clashes, get M8 x 25 bolts and M8 lock nuts (not in S7: **CHECK IN STORE**).

## 4. Rail

1. Screw the **16 saddles** to the top: 2 x #8 x 1-1/2 in through the OSB into a stringer block or joist (32 screws, one pack), 8 per tube, **400 mm pitch** (S7 7.1). The exact positions are **NOT SPECIFIED** (sheet A draws a symmetric 400 mm pitch starting at x = 124, which is my choice). Rule: every screw into wood, none across a seam (x = 305, 2743) or a joist-to-block end-grain joint, saddle webs on the tube line y = +-41 and all 16 in a straight line (straightedge).
2. Slide 2 trucks onto each tube from the end (150 mm apart), lower the tube with its trucks onto the saddles, bond each tube to each saddle (Gorilla epoxy, or VHB). Tubes uncut: flush with both table ends, deburr the ends.
3. **Straightness:** the tubes must be within 1 mm of straight over the platform's length: the plank clears the tube by only 2 mm and the trucks clear the OSB by 2 mm. They do not have to be parallel (the support rail's holes are slotted).
4. **Preload:** push each top bearing down with its 2 M3 screws until a firm finger push (20 to 30 N) moves the truck, no rattle.
5. **End stops:** clamp one at each tube end, 30 mm long, bumper slot 8 mm (printed; the shopper dropped the rubber bumpers). Platform-centre travel is then 137 to 2911 mm (30 mm stop + 107 mm truck half length each end, S7 7.1).

## 5. Carriage

**Do not drill the servo, pulley or idler holes yet.** Sheet C shows the sources disagree on where they go (below). Lay the real parts on the real plank first.

1. **Plank:** measure its thickness t. Platform top must be 62: 42 (truck flange) + t + shim, so the shim is 62 - 42 - t (about 1.7 mm for 18.3 mm plywood; 1 to 2.5 range). Cut 4 tower slots 66 mm long (along x): 38 mm wide on the guide rail (+y), **44 mm wide on the support rail (-y)**. Use the 1-1/2 in spade bit (three overlapping holes) then file.
2. **Trucks** at x = +-75 (truck centres). Each bolts to the plank with 2 x M5 x 40 + washer into the owned M5 inserts in its flange (insert holes 7 mm, 9 deep, from OP; truck-local x = 32, y = +-27). Guide rail (+y): round holes; support rail (-y): holes slotted 5.5 x 10 mm along y. The inserts you own are "screw-in", D says "heat-set": check which, and check the 40 mm screw against the insert depth.
3. **Arm base:** 4 x M5, lugs at plate x = 17.2 and 119.2, y = +-40 (C quoting A page 3.1). **These sit right over the tubes (y = +-41), 2 mm above them:** use flanged screw-in inserts that stop inside the 18.3 mm plank, never through-bolts with nuts under it. Test the pilot size on scrap first (A page 0.6). Also, D says the towers stand 9 mm above the plank under the base footprint: check the real base sits flat (sheet B1).
3b. The shoulder servo, pulley (60 tooth, 120 mm of belt per turn), 2 idler bearings and the belt S-bend: positions NOT SPECIFIED for D. Derived conflict: with the cradle at C's x -140 to -80 the 42 mm pulley hub touches the -75 trucks.
4. **Belt:** run it between the rails (the trucks' inner faces are 7 mm from the centre line), about 25 mm above the table, S-bend over the pulley and two idlers (A page 5.4, wrap about 150 degrees), ends clamped at both end stops. **How a belt on the centre line anchors to a stop that clamps one tube (y = 41) is not drawn in any source.** Cut the belt LAST with 100 mm of tail at each clamp. Length: about 3.4 m (S7), so the 5 m belt, not D's 3 m.
5. **Cable loop:** a loose loop, radius 100 mm or more, from a bungee on a post at the deck centre (D step 10). Inspect every 100 games.

## 6. Arm, mast, cameras, Pi, wiring

1. **Arm:** which long arm goes on this platform is an open question (the only long arm is on Jack's rig).
2. **Mast:** a 25 x 25 steel post at x = -190, up to z = 700, a cross arm, and a camera bar at y = +-75 on each side with cameras at x = -365 and -215 (C). The bracket numbers in C were drawn for a plate ending at x = -150; the D plank ends at -225. Bracket: NOT SPECIFIED. Wait 2 s after a move before taking a still (37 Hz first mode, C estimate).
3. **Cameras:** one stereo pair per board row, matching models; the lens must give about 81 degrees along the 1920 px axis at z 700. Calibrate each pair after mounting; capture stills with the arm parked.
4. **Pi, hub, buck:** C's default is a vented box on the mast bracket (x -212 to -156, y +-28); the user wants it on or inside the platform. A pocket in the plank between the cradle and the base conflicts with the tower slot at x = -75 (derived). **The position is open.**
5. **Wiring:** sheet D. Meter-check A page 6.5b (no continuity between V+ rails) before power. **Do not power both supplies on one bus without isolating servo 7's V+.**

## 7. Markers, boards

- **ChArUco** (CH, DRAFT): dictionary `DICT_4X4_250`; tile 3 x 6 squares, 30 mm squares, 24 mm markers = 90 x 180 mm, two tiles end to end per panel (90 x 365). Panels N1 to N3 and S1 to S3 go in the 3 gaps of each row, centred on the board depth (sheet A). Print 100 % on Letter or A4, matte, check the 100 mm ruler bar to 0.3 mm, spray-glue flat, laminate matte. 16 tiles: 12 in the gaps, 4 on the captured-piece side table (place NOT SPECIFIED). The 10 ft table leaves 313 mm at each end, where CH (written for 8 ft: 8.2 mm) says "no room": CH's fallback of end-face tiles is no longer needed, but nothing places tiles there yet. Mapping by bundle adjustment from the cameras (CH section 3): software draft.
- **Boards:** 4 boards per row, **20 in (508 mm) footprint, 57 mm squares, 26 mm border**, centres at x = 567, 1205, 1843, 2481 (S7 7.1; RS board_centres), near edge **75 mm** from the rail line, 130 mm gaps, 26.6 mm table spare on the far side. 2 ft (610 mm) boards do not fit: -75 mm over the edge and out of the arm's reach (SIMUL_TABLE_BUILD section 2). Give the boards **corner stops or tape marks** (CH: 20 mm free each side of a panel; plop-and-play #429).
- **Clocks: none.** User rule 12-05: "stop worrying about clocks globally. nuke it."
- **Captured pieces:** orderly slots on the table (user, 11-25: "we don't need a bin or a bucket, just place them orderly on the table"; #324). **Slot positions on the 10 ft table are NOT SPECIFIED**: the sources' candidate slots (`graveyard_slots_Bwood.json`) were computed for the old 8 ft B-wood layout.

## 8. First power-on and tests (software is still draft)

1. **Servo ID 7 alone on the bus** (set the ID with only that servo connected; arm unplugged).
2. Mount, then home by stall: `src/robot/carriage_driver.py` homes at 15 mm/s with a gentle torque limit against the end stop (arm stowed first). **Set `stroke_mm` for this table: the default is 2300 and D says about 2350; the platform-centre travel here is 2774 mm** (137 to 2911). Never run on hardware without your say-so.
3. Carriage moves: short jogs first, watch the belt S-bend, the cable loop and the clamps at both ends.
4. Measure roll stiffness at 10 N.m about the beam line on the built platform (estimate 2,600 N.m/rad; the sim stayed clean down to 1,210).
5. Hold at power-off and end-stop repeatability: unmeasured (#400).

**What is still draft and blocks games on the rail:** PR #481 `railctl` (carriage interface, belt error model, closed-loop `move_to`; `RealCarriage` needs `user_approved=True`; its `rail_stops.py` hard-codes the 8 ft table: TABLE_LEN 2438.4 mm and 92 in tubes), PR #482 charuco (localiser and mapping, never run on real frames), and the rail-aware planner (#220: stop per move and carry hop). **Until those land the rail is not usable for games.**

## Tools you need

Drill/driver (Berkeley Tool Lending Library), hammer, tape, square, 48 in straightedge or level, clamps, saw only if the store refuses cuts, 1-1/2 in spade bit (bought), screwdrivers, side cutters, wire strippers, crimper, multimeter, steel rule or calipers (print scale), spring scale or luggage scale to 50 N, 0.5 m stick, 2 kg weight, **dial indicator (not on any list: CHECK)**, soldering or heat-shrink for the servo-bus branch, M5 pilot-size test scrap. A tubing cutter is **not** needed (tubes uncut).

## Inconsistencies

Every conflict found between D rev 2, S7 and the other sources, with the resolution used in this guide and its source. None is merged silently.

| # | Topic | D / other source says | S7 / other says | Resolution here | Source |
|---|---|---|---|---|---|
| 1 | Axles | M8 x 25 bolts + M8 nylon lock nuts (26) | 5/16-18 x 1 in bolts + nylon lock nuts (shopper swap) | Buy S7's; test-fit one in the first printed truck. 5/16 (7.94 mm) fits the 8.4 mm slot and the 8 mm bearing bore, but the 0.4 mm longer bolt and taller nut eat the 0.5 mm margin to the 34 mm limit. Fall back to M8: CHECK IN STORE | D, parts_check_d.json, OP, S7 7.2 |
| 2 | Bearings | 26 (24 + 2 idlers); yaml 30 | S7 7.4: 30 needed, buys 40 | 26 used; 40 bought gives spares | D, yaml, S7 7.4 |
| 3 | Belt | 3 m; stroke about 2.4 m | 5 m; about 3.4 m needed | 5 m (3 m is too short for 3048 mm of tube plus the S-bend and tails) | D, S7 7.1, 7.4 |
| 4 | Saddles | 7 per tube (8 ft yaml, 14 total) | 8 per tube, 400 mm (16 total); D print table also says 16 | 16, 8 per tube; positions NOT SPECIFIED (400 mm pitch) | yaml, D, S7 7.1 |
| 5 | Tube length | cut to 92 in (8 ft step 5) | uncut 10 ft, flush both ends | uncut | D step 5, S7 7.1 |
| 6 | Travel | about 2.4 m between stops; `stroke_mm` 2300 (driver default) / 2350 (D step 11) / 2290 (A) | platform-centre travel 137 to 2911 = 2774 mm; belt 3.4 m | 2774 mm: set `stroke_mm` for this table; RS limits still say 184.7 to 2253.7 (8 ft) | S7 7.1, RS, carriage_driver.py |
| 7 | Board centres vs stops | #345 scans used the 8 ft limits (board 1 centre 262.2 mm) | 10 ft: board 1 centre 567, station 397 | scans extrapolated by +353 mm of end travel: see reach status | #345, S7 section 6 |
| 8 | Plank | D: 450 x 150 mm | S7 7.2: 23/32 in 2 x 2 ft panel cut to 17-3/4 x 6 in | same thing (450.85 x 152.4 mm); no conflict | D, S7 |
| 9 | Saddle screws | M5 x 16 into table inserts | #8 x 1-1/2 in bugle wood screws (32) | #8 wood screws, the table is wood | D step 3, S7 7.2 |
| 10 | M5 for trucks | 8 x M5 x 40 into "heat-set" inserts | M5 x 40 pan head (8) + 8 washers; owned inserts are "screw-in" | use S7's screws; check insert type and depth | D, yaml, shopper note |
| 11 | M3 screws | M3 x 8 grub screws (16) for preload | shopper substitutes M3 x 8 button head (true grubs not found) | button head cap screws: check they push the bearing slot as a grub screw does | D, final_list.md |
| 12 | Shims | 1 per truck | yaml: 8 rings | one ring per truck bolt (8) | D step 7, yaml |
| 13 | Tube cutter | needed to cut 92 in | tubes uncut, no cutter | none bought | S7 7.2 |
| 14 | "Do not buy until bench test passes" | D step 1 | S7: one store trip, buy all | one trip; keep receipts, tubes uncut and unbonded until tests 1 to 4 pass | D, S7 7.5 |
| 15 | Bench test vs return | D: cut a 1 m piece and bond/groove it | S7 7.5: tubes stay uncut for return | whole-tube test, no bonding; test 5 conflict raised in section 3 | D, S7 7.5 |
| 16 | Rail butt joint | S7 7.1: rail piece butted on a joist | S7 joist positions put the joint 1-3/8 in off the joist at 90-1/8 in | the 21 in sister board covers it; decide on the floor | S7 7.1 (its own conflict) |
| 17 | ChArUco layout | CH: written for 8 ft, 8.2 mm end margin, "table is full" | 10 ft: 313 mm each end | panels in the gaps as CH; end margin free; side table still unplaced | CH, S7 |
| 18 | Power | D step 11, user: servo 7 on the arm's supply | A 6.5, 6.5b: servo 7 on its own 12 V 3 A, V+ cut; C: 24 V feed and bucks | NOT DECIDED (open question 5); sheet D shows the user's version | A, C, D |
| 19 | Wire gauge | D step 10: 12 V pair | C: 12 V in 0.5 mm2 over 4 m drops 2.5 V at 8.3 A | NOT SPECIFIED: thicker pair, or C's 24 V feed | C, D |
| 20 | Servo cradle position | C: x -140 to -80, y -24 to 14 | D trucks at x = +-75, slots 44 wide on -y | cradle overlaps the -y slot by about 5 mm; pulley hub touches the -75 trucks; NOT RESOLVED | C, D, derived |
| 21 | Pi pocket | C alternative: pocket x -75 to -9 in the plank | D tower slots at x -108 to -42 | not possible; Pi goes in a box | C, D, derived |
| 22 | Pi box | C: box 100 x 70 x 35 | C: footprint x -212 to -156, y +-28 (56 x 56) | not resolved | C |
| 23 | Mast bracket | C: plate rear edge x = -150, bracket x -215 to -150 | D plank rear edge x = -225 | bracket NOT SPECIFIED for the D plank | C, D |
| 24 | Arm base bolts | C: M5 through holes with nuts below, or flanged inserts | lugs at y = +-40 are over the tubes, 2 mm clearance | inserts only | C, D, derived |
| 25 | Tower height | D: platform top 62 mm | D: towers 9 mm above the plank under the base footprint | base may rest on the towers: check the real base | D |
| 26 | Belt anchor | D step 8: clamps on the end stops | end stop 30 x 50 clamps one tube; belt is on y = 0 | NOT SPECIFIED | D, parts yaml |
| 27 | Belt clamps and idlers | D lists them | D's print table has no files for them | use option A parts (`stl/belt_clamp.stl`, `idler_bracket.stl`), fit unchecked | D, A |
| 28 | Software table size | RS: 4 x 8 ft table, 92 in tubes | 10 ft table | RS must be updated before it plans on this table | RS, S7 |
| 29 | Board 4 reach | S7 section 6: "no #345 scan yet" | #345 12-06: "board 4 never binds" (row 2, 8 ft limits) | trust only for the 8 ft limits; not computed for the 10 ft table | S7, #345 |

## Reach and the HOLD on boards (evidence)

**Claim in PR #512:** "the 10 ft table reaches all 64 squares on the end boards, no shoulder change." Evidence:

- **It rests on kinematic scans, not executed sweeps.** Reach of a point at grasp height within 15 degrees, with the carriage free to slide: row 2 (board 4 of the layout) dibs jobs 11703, 11704, 11771 to 11773 (+ 11735 to 11746 for the mirrored station); row 1 job 11876 (12-06 06:15Z). Their tables stop at 300 mm of extra end travel; the 10 ft table's 353 mm is extrapolated. At the real shoulder floor (-7 degrees) with today's +48 mm arm offset, 300 mm gave **63 of 64** squares (a1 missing) in row 2 and 64/64 only for m = 0 or less. 353 mm is expected to reach all 64, but this was not scanned.
- **Executed slide hops were never run** (#345, 12-06 03:09Z: "executed slide hops are NOT run yet"). Row-1 scans were queued for GitHub.
- **Executed evidence that exists is for a fixed station**: dx = -170, dy = -15 (board toward the rail), floor -55 (the shoulder fix, not on the real arm), 57 mm board: all 64 clean, worst miss 2.6 mm, farthest square 616 mm (jobs 7471, 7532, 7533; clearance with the mast and loop: 11546 to 11555, 11572 to 11575). At the real -7 floor, a station-only scan found **no** (dx, dy) window with all 64 squares (jobs 10942, 10943, 12-05). The window was a few millimetres wide (a8 only clean at dy -13 to -15).
- **Shoulder fix:** PR #464 (A off-centre fix vs B on-centre fork) is merged, marked NOT FINAL. With the 10 ft table the slides replace it for reach; whether it is still needed (for grasp tilt at the far corners, lean 15 to 17 degrees at 612 to 616 mm) is not answered by any source.
- **HOLD:** "HOLD stays; layout NOT final" (#345, 12-05 03:26Z, and 12-02, 12-03 08:53Z: "trim and board-size hold stays until it passes"). **Nothing found later lifts it.** The hold covers buying boards with squares of 57 mm or less and trimming a border (the 15 mm trim, dy -15). Your own words: 12-06 "I have a 42mm board (solid wood) and two 57mm boards (with warp)". The table design assumes eight 20 in (508 mm) boards with 57 mm squares, and no trim: **do not buy boards yet.**
- Pan axis to the playing-area near edge here: 75 mm + the 26 mm border = 101 mm. #406 (executed, single 57 mm board): pan axis 100 mm passes the four far corners; 75 mm fails. That test's shoulder floor and station are not stated in what I read.

## Open questions for you (raised, not answered)

1. **Which long arm goes on the carriage?** The only long arm is on Jack's rig for the 42 mm board work.
2. **Where is the table being built** (a 10 ft flatbed, a table 3 m long, a door at least as wide as 1219 mm)? The table weighs about 75 kg (S7 estimate).
3. **Is the shoulder fold fix** (PR #464, cord only / A / B, NOT FINAL) **still needed** with the 10 ft table? S7's title says "no shoulder change", the evidence above is kinematic only.
4. **Bench test 5 vs returning the tubes:** accept a possible groove on a kept tube, or buy a third 10 ft tube ($14.84 before tax, S7 7.2) as the test tube?
5. **Power:** the user's single 12 V supply (D) or servo 7's own 12 V 3 A supply with V+ cut (A 6.5), or a 24 V feed (C)? And which wire gauge for the loop.
6. **Where do the Pi, hub, buck and the servo/pulley/idlers go,** given the conflicts on sheet C? Who runs the arm bus: the Pi on the platform or the laptop?
7. **Boards:** which eight, given the HOLD? Your two 57 mm boards: what is their footprint (the table assumes 508 mm)?
8. **Mast steel:** no saw on any list; buy a pre-cut tube or borrow a saw?
9. **Captured-piece slots** and where the 4 spare ChArUco tiles go.

## What is NOT known / not tested

- Nothing is built, printed, bought or tested. Every stiffness number (2,600 N.m/rad roll, 14 Hz and 6 Hz frame, 37 Hz mast) is an estimate; the 10 ft sway and sag were scaled by hand, not re-run through `table_model.py`.
- Truck geometry never printed; 2 mm clearances (plank over tube, truck over OSB); EMT wall 1.07 mm and OD 23.4 mm are nominal (measure).
- Servo horn pattern and cradle pocket (placeholders, #400); printed GT2 teeth; holding torque at power off; real arm offset (+48 mm?); real end-stop error of the ChArUco localiser.
- Reach on the 10 ft table (see above): kinematic, extrapolated, no executed slides.
- Not in any source: saddle x positions, along-rail brace attachments, belt anchor at the stops, servo/pulley/idler layout, Pi/hub/buck positions, wiring gauge and fuses, bus adapter model, camera models, captured-piece slots, hours per print.
- Software: PR #481, #482 and the rail-aware planner (#220) are drafts; RS knows only the 8 ft table.
- No price in this guide is an estimate: everything not read from a listing says CHECK.
