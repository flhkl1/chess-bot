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

*Sheet A.* Top view of the table (boards, ChArUco panels, tubes, saddles, stops, platform at both ends) and the frame under it. Panel A: boards, panels, slots, platform and travel are read from `layout_10ft_D.json` rev 2 (geom10, PR #594); saddles and the frame are `docs/simul_build/src/table_layout.py` (table agent). Panel B: frame plan (120 in, flush with the top). Panel C: one rail from the side (legs, braces, joint). Source: `docs/simul_build/src/fig_a.py`.

![B1. Cross-section at a truck](simul_build/b1_cross_section.png)

*Sheet B1 (rev 5).* Section at a truck, and a section through the arm base lugs (inserts, screws, the 2 mm over the tubes).

![B2. Side view of the platform, mast, cameras, Pi](simul_build/b2_side_view.png)

*Sheet B2 (rev 5).* Side view with the camera mast (z 703), the Pi box on the post, the servo cradle, belt height and the arm base flat at 62.

![C. Carriage detail from above](simul_build/c_carriage_plan.png)

*Sheet C (rev 5).* The plank (525 x 150) with 4 tower slots (trucks at x -72.2 and 236.0, arm facing +x, servo drive in front of the base), the base and its lugs, the servo cradle, pulley, idlers and belt path, the mast foot, the Pi box and the cameras. Sources in `docs/simul_build/src/`.

![D. Wiring diagram](simul_build/d_wiring.png)

*Sheet D (rev 5).* One 12 V supply, fuses, the loop, the Pi on the platform. Orange tags mark prices not read.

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
| Powered USB 3 hub (4+ ports, external 5 V adapter); SD card, cooler | | **CHECK**: no plain 4+ port hub listing read. Adafruit's #6531 USB-C dock ($32.95) and #6533 ($39.95) are docks, not confirmed to fit | NOT SPECIFIED |
| 12 V to 5 V 5 A buck for the Pi | 1 | Pololu D24V50F5 #2851 "5V, 5A Step-Down Voltage Regulator": **$32.95**, input 6 to 38 V, bare output pads (needs a USB-C pigtail or the Pi's 5 V pins: CHECK a pigtail); rationed, backorder allowed (read 12-08). Alt Pololu D36V50F5 #4091 5.5 A $44.95 | https://www.pololu.com/product/2851 |
| ONE 12 V supply, **12.5 A or more** (rev 5 power design, section 6.5; worst case 8.3 A is 66 percent of 12.5 A, three stalled arm servos 11 A is 88 percent: a 17 A LRS-200-12 gives more margin, not read) | 1 | Mean Well LRS-150-12 "12V 12.5A 150W Enclosed LED Power Supply": **$29** (olympianled.com, MAP pricing, "contact for availability": stock NOT confirmed; read 12-08) | https://olympianled.com/products/mean-well-lrs-150-12 |
| 14 AWG 2-conductor ultra-flexible silicone wire, 4.5 m (15 ft, loop + slack) | 15 ft | ProtoSupplies "Silicone Wire, 14AWG, Ultra Flexible, 2-Conductor": **$2.25 per foot** (about $33.75 for 15 ft), red and black, 55 in stock (read 12-08) | https://protosupplies.com/product/silicone-wire-14awg-ultra-flexible-2-conductor/ |
| XT60 male-female pairs (2 pairs needed: supply end and Pi box; buy 3) | 3 | Pololu #2175 XT60 pair **$2.95** (5 for $2.77), backorder allowed; SparkFun XT60 pair **$2.50**, in stock (read 12-08) | https://www.pololu.com/product/2175 ; https://www.sparkfun.com/xt60-connectors-male-female-pair.html |
| Inline ATO/ATC blade fuse holder with leads (x 2) + fuses 3, 5, 7.5, 15 A | | **CHECK**: BC Robotics inline ATO/ATC holder $2.95 (probably CAD) was out of stock; fuse assortment (SIM&NAT, Amazon B0CN6TVHKH) not read (Amazon 503) | NOT SPECIFIED |
| Camera mast post: **Everbilt 1 in. x 3 ft. Plain Steel Square Tube, model 1007, Home Depot internet # 332733422 (both from the listing URL; page not read, so gauge and in-stock are unconfirmed)**; the 3 ft (914 mm) stock is cut to **635 mm (25 in)**, scrap 279 mm. **Belongs in section 1's Home Depot list (sent to the table agent 12-08)**. **Hacksaw: borrow from the Berkeley Tool Lending Library (decided 12-08), not bought** | 1 | **PRICE: CHECK** (Home Depot page not readable, 403, tried again 12-08). A search snippet said $27.27 (category pages $30.38 and $31.20): NOT a read price. Emeryville stock unknown | https://homedepot.com/p/Everbilt-1-in-x-3-ft-Plain-Steel-Square-Tube-1007/332733422 |
| M5 x 16 screws x 8 + 4 M5 x 12 (idler brackets) + 4 M4 x 12 (cradle) + M5 washers; inserts are YOUR ATHYUTH kit (M5x10 x 12 used, M4x10 x 4 used) | | **CHECK** (Home Depot blocked; a snippet mentioned Hillman M5 x 16 button head 10-pack #44474 about $5.99: not read) | NOT SPECIFIED |
| Optional e-stop (not in the first build): inline 12 V DC mushroom or kill switch rated 10 A or more | 0 or 1 | **CHECK**: Alpinetech 22 mm NC (Amazon B07DWM4KP1) found in a snippet, 12 V DC rating NOT verified, page not read | NOT SPECIFIED |
| 3-pin servo cable | | **CHECK** (S7 7.4: no real 3 m servo cable listing found; "use the arm's spare cable") | NOT SPECIFIED |
| Print supplies for ChArUco: matte paper, spray adhesive, matte laminate | | CH quotes search-snippet prices only: **CHECK** | |

Online total read so far: bearings $17.98 + servo $22.00 + belt $31.99 = **$71.97**, plus servo shipping. Rev 5 additions with a price READ 12-08: supply $29 (stock unconfirmed) + wire about $33.75 + 3 XT60 about $7.50 to $8.85 + buck $32.95 = about $103 to $105 before shipping and tax; items without a read price (hub, fuses and holders, screws, steel tube, cameras, e-stop) stay **CHECK**.

## 0. Print now

Your kit is **PLA on an X1C (256 x 256 bed)**. D recommends **PETG for the trucks**: PLA creeps under the bearing preload. If you have PETG, use it for trucks only, otherwise print PLA and re-check the preload after 24 h (bench test 5). D's settings: 5 perimeters, 40 % infill, trucks 60 %. Files are in `hardware/simul_rail/stl_d/` (PC: all fit the X1C and the MK3S+ bed, all watertight).

| File | Qty | Size (mm) | Grams (D) | Hours |
|---|---|---|---|---|
| `truck.stl` | 4 (print **1 first**) | 64 x 68 x 69 | about 115 each | NOT KNOWN: slice it (PC has volume only) |
| `tube_saddle.stl` | 16 (8 per tube, S7 7.1) | 40 x 13 x 20 | about 9 each | NOT KNOWN |
| `end_stop.stl` | **4** (one per tube end: 2 tubes x 2 ends) | 30 x 50 x 32 | not given (volume 33.3 cm3, rev 5: through holes) | NOT KNOWN |
| `pulley60_hub.stl` | 1 | 42 x 42 x 12 | not given (solid 10.2 cm3) | NOT KNOWN |
| `hardware/simul_rail/stl/servo_cradle.stl` | 1 | 60 x 38 x 21 | not given | NOT KNOWN |
| shim rings, about 20 x 5 mm, thickness from your plywood | 8 | | | print to fit |
| belt clamps, idler brackets (`hardware/simul_rail/stl/belt_clamp.stl` x2, `idler_bracket.stl` x2): option A parts; D lists clamps and idlers but no D files for them | 2 + 2 | | | fit with D NOT CHECKED |

D's total PLA estimate: about 650 g. The grams are D's estimates, the hours are not in any source.

**Placeholders. Do not trust these two until a test print:**

- The **pulley's horn bolt pattern** (4 x M3) and the **servo cradle's pocket and holes** are PLACEHOLDERS (#400). Print a **10-tooth strip** of the pulley first and try the belt on it. Measure the real servo horn.
- The truck is a second-revision geometry never printed: windows, axle slots and screw holes are estimates. Print one, fit 6 bearings and the bolts before printing the other three.

## 1. Store trip (Home Depot Emeryville #627, 3838 Hollis St)

**Phone checklist (public, do not edit):** https://claude.ai/artifact/HfoH18WwDkQQeSCCprjCJS . **It is out of date after this revision (nails: 3 boxes there, 6 here; the cut list changed). Main publishes a new private checklist after the freeze; until then this section is the list.** Revision: table agent, 2026-12-08, against geometry file `layout_10ft_D.json` rev 5 (PR #594; the table's own numbers do not depend on the platform: only the end-stop details do). **Not frozen: hold the lumber, OSB and tubes until main says the geometry is frozen.**

Walking order by aisle. Prices are S7 7.2 (listings read 12-05); only the nails line changed. The total includes tax.

| Aisle / bay | Item | Model # / Internet # / SKU | Qty | Unit | Line |
|---|---|---|---|---|---|
| 09 / EC1 | Gorilla 0.85 fl oz epoxy (5 min) | 42001 / 100670610 / 757442 | 1 | $5.98 | $5.98 |
| 18 / 013 | Diablo 1-1/2 x 6 in spade bit | DSP2170 / 312953378 / 1005269769 | 1 | $7.97 | $7.97 |
| 20 / 007 | Everbilt M5-0.8 x 40 mm pan head screw, 2 pc | 836611 / 321071559 / 1008004698 | 4 | $1.95 | $7.80 |
| 20 / (ask) | Everbilt M5 stainless flat washer, 4 pc | 864408 | 2 | $2.97 | $5.94 |
| 20 / 008 | Grip-Rite 10d vinyl-coated common nails, 1 lb (**the count is not on the tile: CHECK the box.** Bright 10d runs 63 to 66 per lb from search snippets, not this SKU. The nail schedule in section 2 needs 346: **6 boxes if a box holds 58 or more (6 x 63 = 378 at the snippets' count); a 7th if it holds under 58**) | 10CTDC1 / 100159571 / 332577 | **6** (was 3) | $7.37 | **$44.22** (was $22.11) |
| 20 / 011 | Everbilt #8 x 1-1/2 in bugle screws, 50 pk (32 saddle screws needed) | 802682 / 204283332 / 157687 | 1 | $6.87 | $6.87 |
| 20 / 017 | Everbilt 5/16-18 nylon lock nut, 15 pk | 802622 / 204325605 / 141879 | 2 | $4.57 | $9.14 |
| 20 / 019 | Everbilt 5/16-18 x 1 in hex bolt, 50 pk (1 in stock) | 800710 / 204281546 / 504645 | 1 | $11.98 | $11.98 |
| 22 / 001 | 2x4x92-1/4 in #2 premium fir, hand-picked straight | 00418 / 302284244 / 603503 | **14** | $3.65 | $51.10 |
| 22 / EC1 | OSB 7/16 4x8, whole, flat | 386081 / 202106230 / 386081 | **2** | $13.63 | $27.26 |
| 27 / 003 | ProWood 23/32 in 2 x 2 ft sanded plywood panel (the plank) | 109121 / 202093835 / 300950 | 1 | $15.98 | $15.98 |
| 45 / 003 | Wheatland 3/4 in x 10 ft EMT, no couplings, **not cut** | 0550110000 / 202068040 / 203114 | 2 | $14.84 | $29.68 |
| 20 / 011 | **NOT PRICED:** #8 x 2-1/2 in (or 3 in) bugle screws, 4 for the end stops and 4 for the belt-anchor bars (the stops are 32 mm of plastic, so 1-1/2 in screws would not reach the end joist), a small pack | **CHECK IN STORE** | 1 | CHECK | CHECK |
| | **Subtotal / tax 10.5 % / total** (without the CHECK line) | | | | **$223.92 / $23.51 / $247.43** |

Arithmetic: 5.98 + 7.97 + 7.80 + 5.94 + 44.22 + 6.87 + 9.14 + 11.98 + 51.10 + 27.26 + 15.98 + 29.68 = 223.92 (S7's own sum with 3 boxes, 201.81, re-added and correct). Tax 223.92 x 0.105 = 23.51. Whole build: $247.43 + $71.97 (online) + $19.00 (truck) = **$338.40**, plus optional items, the M3 screws, servo shipping and everything marked CHECK.

**A 15th board ($3.65 + $0.38 tax = $4.03, RECOMMENDED; you buy it):** the frame uses all 10 braces; a spare board gives 6 more braces for the racking-test fallback.

**Third tube for bench test 5 (your call, main recommends it):** +1 EMT $14.84, +$1.56 tax = $16.40 (same listing).

Optional (skip if you own it): sanding sheets $6.98, Titebond 5063 $3.98, HDX 24 in bungee $3.28, Stanley 48 in level $14.97 (the straightedge for the rail line), total $29.21 + tax. **CHECK IN STORE (not priced):** a handsaw, only if the store refuses the 6 in plank rip or the 12 in OSB strips. **Optional swap, not needed:** two 10 ft 2x4s as one-piece rails (120 in, no joint, no extensions, no sisters). No listing was read: price, stock and bow are unknown, so nothing here depends on them. If the store has straight ones, the swap removes the 2 extensions and 2 sisters but changes nothing else in the frame (the joist at 92-1/4 goes back to 92).

**What changed in this revision, and why:** (1) the frame is 120 in, **flush with the top** (S7: 116-1/4 in with 1-7/8 in of top overhanging each end). The overhang left the top's end-edge nails (3/8 in in) over air, and put the end stops and belt anchors on bare OSB. (2) The rail joint: S7's 92-1/4 + 24 in joint fell 2-1/8 in off its nearest joist. Now 92-1/4 + 27-3/4 in, **rail B turned end for end so the two splices are staggered** (at 92-1/4 and 27-3/4 in; both at one station left the right end 1.4 to 5.7 mm soft in the model), and the joists at 92 and 28 in are moved 1/4 in to centre on the joints. (3) The 4 corner legs sit against the seam joists, not in the corners (section 2 step 5 says why). (4) The nail count (3 to 6 boxes). (5) 10 braces, not 8: the 2 spares now sit across on the middle legs from the start, so the racking criterion stays at S7's 0.5 mm across. Nothing else on the list changed.

**Truck rental:** Emeryville Rental Center #627, (510) 450-8418. 10' flatbed T250, **$19.00 per 75 min**. Carries the two 10 ft tubes (120 in, no margin in a 10 ft bed: ask the bed length at pickup), the 2 OSB sheets and the 92-1/4 in boards. Age 21+, license, insurance proof, credit card, refuel before return (`shopping_list.md`). Ask for the cuts before renting, or rent after: 75 minutes must not be spent at the saw.

### Cut list (ask the associate: 45 stud cuts exceed a courtesy allowance; straight crosscuts, kerf 1/8 in; measure from a factory end)

| Board (#00418) | Cuts | Result |
|---|---|---|
| 1, 2 | none | the two rails, 92-1/4 in |
| 3, 4, 5, 6 | 44-3/4 then 44-3/4 (2 cuts each = 8) | 8 joists |
| 7 | 44-3/4, then 4 x 9-3/4 (5 cuts) | the 9th joist + 4 end stringer blocks |
| 8, 9 | each: 14-1/4, 14-3/4, 14-1/2, 14-1/2, 14-3/4, 14-1/4 (6 cuts each = 12) | 12 interior stringer blocks: one board per tube line, cut to the joist gaps in this order from the table end |
| 10, 11 | 29-1/2 x 3 each (6 cuts) | 6 legs (4 corner + 2 middle) |
| 12 | 27-3/4, 27-3/4, 21 (3 cuts) | 2 rail extensions + 1 sister board |
| 13 | 21, then 4 x 15 (5 cuts) | 1 sister board + 4 knee braces |
| 14 | 6 x 15 (6 cuts) | 6 knee braces (10 in all with board 13's 4; no spare unless you buy a 15th board) |
| OSB sheet 1 | none | the middle of the top |
| OSB sheet 2 | 12 in, then 12 in more (2 cuts across the 48 in width) | the 2 end strips 12 x 48 in (the 72 in rest is spare; 12 in is the usual minimum cut width: ask) |
| Plywood 2 x 2 ft | 17-3/4 in off, then a 6 in rip | the plank 17-3/4 x 6 in (= 450 x 150 mm); the rip is under the 12 in minimum: ask, else cut at home |

Check of the sums with 1/8 in kerf (script `docs/simul_build/src/table_layout.py`): boards 3 to 6 use 89-3/4 of 92-1/4 in; board 7 84-3/8; boards 8, 9 87-3/4; boards 10, 11 88-7/8 (3 legs); board 12 76-7/8; board 13 81-5/8; board 14 90-3/4. All fit. Pieces needed: 2 rails, 2 extensions, 2 sisters, 9 joists, 12 + 4 blocks, 6 legs, 10 braces: 14 boards exactly as S7 bought.

At home: nothing on the tubes (uncut; deburr the ends with the sanding sheet). Keep the **receipt for the tubes** (see section 3).

## 2. Build the table

The table is built from the numbers in this section and on sheet A. They come from `docs/simul_build/src/table_layout.py`, which also checks them (saddle screws, cuts, nails, brace clearance). **All lengths are inches, measured from the end of the table (x = 0 is the outer face of the end joist = the end of the rails = the end of the top).** Build **upside down** on a flat floor: the rails lie on their top edges, so every member's top is flush by construction. The frame is **120 x 47-3/4 in** and the top is 120 x 48 in, so they are flush at the ends; the top overhangs 1/8 in on each long side.

**Members (2x4 on edge unless said, 1-1/2 x 3-1/2 in, tops flush with the rails):**

| Member | Count | Where (x in inches from the end) | mm |
|---|---|---|---|
| Rail A (the -y rail) | 1 | the 92-1/4 board at x 0 to 92-1/4, then a 27-3/4 piece to 120; joint centred on the joist at 92-1/4 | joint 2343 |
| Rail B (the +y rail) | 1 | **turned end for end**: a 27-3/4 piece at x 0 to 27-3/4, then the 92-1/4 board to 120; joint centred on the joist at 27-3/4 | joint 705 |
| Sister boards, 21 in | 2 | on the **outer** face of each rail, centred on its joint | |
| End joists, 44-3/4 | 2 | flush with the rail ends: x 0 to 1-1/2 and 118-1/2 to 120 | centres 19, 3029 |
| Interior joists, 44-3/4 | 7 | centres 12, **27-3/4**, 44, 60, 76, **92-1/4**, 108 (the two in bold are moved 1/4 in off the 16 in grid to centre on the joints) | 305, 705, 1118, 1524, 1930, 2343, 2743 |
| Stringer blocks | 16 | 8 per tube line, centred on y = +-41 mm, between joist faces, cut to the gaps: x 1-1/2 to 11-1/4 (9-3/4 in), then 14-1/4, 14-3/4, 14-1/2, 14-1/2, 14-3/4, 14-1/4, then 9-3/4 (108-3/4 to 118-1/2) | |
| Legs, 29-1/2 | 4 corner + 2 middle | corner: x 12-3/4 to 16-1/4 and 103-3/4 to 107-1/4 (against the seam joist's inner face); middle: x 60-3/4 to 64-1/4 (against the middle joist's +x face); wide face against the rail's inner face, top flush with the rail top | |
| Across braces (15 in) | 6 | one per corner leg and one per middle leg, flat on the joist's face beside the leg (about 45 degrees) | |
| Along braces (15 in) | 4 | one per corner leg, flat on the rail's inner face (about 62 degrees) | |

1. **Rails and joints (staggered).** Lay the rails tops down with the pieces butted end to end, no gap. Rail B is rail A turned end for end, so the two joints are 65 in apart (92-1/4 and 27-3/4 in from the same end). Nail a 21 in sister on the OUTER face of each rail, centred on its joint, 6 nails on each side of it (two rows of 3, staggered). 10d nails (3 in) go through the 1-1/2 sister and 1-1/2 rail and stop about 1/16 in short of the far face: drive to flush, do not let a tip come through. **Why this joint:** S7 butted the 24 in piece "on a joist", but its own joist grid (10-1/8, 26-1/8, ... 90-1/8, 106-1/8 in from the frame end) puts the 92-1/4 in joint 1-3/8 in past the face of the joist at 90-1/8 (2-1/8 in from its centre). Here each joint is centred on a joist. **Why staggered:** with both joints at one station the model's right end is 1.4 mm soft under 500 N with the nailed sister (5.7 mm if the splice carried no moment); staggered it is 1.0 mm at either end (1.6 mm at worst), step 8.
2. **Joists.** Mark the centres from the table above on both rails (from x = 0 at the end of the rail's long board for rail A, and the end of its short piece for rail B: mark from the table end for both, not from the board). Nail each joist between the rails, 3 nails per end through the rail (into the joist's end grain), joist ends tight to the rail. A moved joist takes 2 nails from each of the two rail pieces at its joint (each rail end bears 3/4 in on the joist), kept 3/8 in or more from the joist's edges. Check the diagonals of the frame are equal within 1/8 in before moving on.
3. **Stringer blocks.** Mark y = +-41 mm (1-5/8 in) from the table's centre line on the end joists and the first interior joist, snap a line, and set the blocks centred on it, **each cut to its own gap** (the table above; a block 1/4 in short of the gap is fine, a long one is trimmed). The blocks are in line, so a nail cannot be driven through a joist into both ends: **toe-nail each block end into the joist face, 2 nails per end** (3 in nails, 45 degrees; start them 1 in from the end). The saddle screws are pre-drilled when the top is on (section 4 step 1).
4. **Legs.** Lay each leg flat on the floor beside the rail so its top end is flush with the rail top (the floor), wide face against the rail's inner face. Corner legs: tight against the **+x face of the seam joist at 12** (and the -x face of the one at 108). 4 nails through the rail into the leg, **2 through the seam joist's far face into the leg's edge**. Middle legs (one per rail): tight against the +x face of the middle joist at 60, 4 nails through the rail, 2 through the joist's -x face. A nail through the 1-1/2 rail goes the full 1-1/2 thickness of the leg: drive to flush.
5. **Knee braces (this was NOT SPECIFIED; derived from a geometry check, script `table_layout.brace_fit`, run for BOTH ends).** *Why the corner legs moved:* with a leg in the corner (x 1-1/2 to 5) a 15 in brace along the rail would have to stop inside the 6-1/4 in between the leg and the seam joist. The joist ends butt the rail's inner face over its whole top 3-1/2 in, so a brace lying on that face collides with them. With the leg against the seam joist the bay to the next joist is **10-3/4 in at both ends** (the next joists are the moved ones at 27-3/4 and 92-1/4).
   - **Along brace** (4): a 15 in board, square cuts, lying FLAT on the rail's inner face beside the corner leg, on the middle side of the leg (toward x = 60). Its lower corner touches the leg's edge, **15 in below the rail's top edge** (z about 14-1/2 in from the floor when standing). It leans **about 62 degrees from the rail** so its far corner is 1/4 in below the rail's top edge and **at least 5/8 in short of the next joist's face** (computed: 0.62 in at both ends; at 45 degrees it hits the joist). **Nail it from the inside:** 4 nails through the brace into the rail (two of these braces sit behind a sister board, so nails from the rail's outer face would only end in the sister), 2 toe nails through the lower end into the leg. Mirror at the other end.
   - **Across brace** (6: 4 corner + 2 middle): a 15 in board lying flat on the joist's face beside the leg, on the middle side: the +x face of the joist at 12 and the middle joist at 60, the -x face of the one at 108. Its lower corner touches the leg's inner face, about 13 in below the rail top, running toward the middle at about 45 degrees; far end 1/4 in below the top edge (the stringer blocks are more than 7 in away). 4 nails through the joist's far face into the brace, 2 toe nails into the leg.
6. **Flip, top.** Flip the frame. Lay OSB sheet 1 in the middle (x 12 to 108) so its two short edges lie on the seam joists' centres, and the two 12 in strips at the ends, the cut edges butted to it with a 1/8 in gap. Nail the sheet 3/8 in in from each edge every 6 in (the outer edge lands on the end joist, rail or seam joist; at the seams each sheet's nails are 3/8 in from the seam, inside the 1-1/2 joist), and every 12 in down the 5 interior joists (the seam and end joists are already covered). **Sink the nail heads along the end strips' edges: the captured-piece slots sit there.** Check flatness of the two tube lines (y = +-41) with the straightedge: flat to 1 mm; sand or shim if not.
7. **Nail schedule (10d, count to buy):** joist ends 54, stringer blocks 64, legs 36, braces 60 (10), rail splices 24, OSB outer edge 56, OSB seams 32, OSB field 20 = **346**. 6 boxes hold 378 at about 63 per box: **CHECK the count on the box** (buy a 7th under 58 per box). S7's "about 170" was not derived from a schedule and is replaced.
8. **Racking test (before any rail part goes on).** Inputs and outputs come from `table_model.py` (new section "10 ft table, own inputs"), re-run for this table (dibs job 12353 and a rerun, single thread), not scaled. **Inputs:** lumber 1,192 in = 54.3 kg (4.2 kg per 92-1/4 board, assumed), OSB 120 x 48 in = 25.0 kg (assumed 20 kg per 4x8), 2 EMT tubes 3.6 kg, platform + trucks + arm + cameras 8 kg (assumed), 8 boards with pieces 16 kg (assumed): **91 kg without the boards, 107 kg with them**. 6 legs, 4 corner legs braced along and across and the 2 middle legs braced across, nailed joints 1 N/um per nail (assumed), E = 9,000 N/mm2, leg height 0.75 m. Splice: a rotational spring of 1.8e4 N.m/rad (6 nails a side, 1 N/um, two groups in series, assumed) between the continuous and the free-hinge bounds. **Outputs (estimates):**

   | Quantity | Predicted | Pass criterion (measured) |
   |---|---|---|
   | Along (x), 50 N at the top | 0.09 mm, 12.5 Hz (11.6 Hz with boards) | at most 0.5 mm (the braces carry it; more means loose braces) |
   | Across (y), 50 N at the top of a long side | 0.32 mm, 6.6 Hz (6.1 Hz with boards); 0.48 mm if only the 4 corner across braces are fitted | at most **0.5 mm** (S7's number, kept) |
   | Sag, 100 N on the middle of the top over the middle joist, dial on the top | 0.15 mm (0.79 mm with NO middle legs) | at most **0.5 mm** (S7's 1 mm would pass a table with no middle legs) |
   | Sag, 100 N at x = 1000, mid-bay | 0.22 mm | at most 0.5 mm |
   | 100 N on the middle of the top on a splice line (x = 705 or 2343) | 0.2 to 0.3 mm (continuous to nailed); 1.1 mm if the splice carried no moment | at most 0.5 mm |
   | 200 N push along x on an end stop's top (carriage stall plus a bump, assumed) | 0.36 mm | at most 1.0 mm |
   | 500 N straight down on the very end | 1.0 mm at the rail tips (staggered splices, nailed sister); 1.6 mm worst | at most 1.5 mm |

   How: push with a 5 kg weight over a pulley or a spring scale at top height; dial indicator on a stand fixed to the wall or the floor, not to the table. Rail sag under the table's own weight is 0.09 mm with the middle legs and **2.8 mm without** them (0.6 mm with a free-hinge splice). **If across is 0.5 to 1.0 mm or a splice sags:** glue the joists and splice (Titebond, optional list) and re-nail; **a 15th board ($3.65, recommended) supplies 6 more braces** to put across on the first-bay joists. **If anything is worse:** stop and look for a loose joint; do not go on to the rail.
   **Tipping (same model):** about the long leg line safety 9.3 bare, 10.9 with boards; about the end leg line 14.9 bare and 17.5 with boards (arm fault torque 29 N.m treated as external). **A person on the end edge (the legs are 14-1/2 in in from the ends):** 400 N leaning 8.2, 1,000 N sitting or standing 3.3 (still above 3). The end cantilever bounces at about 36 Hz (rails only). Tell people not to sit on the end.
   **Frequency matters to the cameras:** the across mode is about 6 Hz. A 6 Hz mode with 3 % damping (assumed) rings for about 0.9 s per e-fold, so the **"wait 2 s after a move" rule (C, 37 Hz mast) is replaced by a measured settle wait**: section 8 step 5 gives the ring-down measurement, the pass number (1.0 s) and the formula (1.5 x worst measured time, at least 0.5 s).

## 3. Bench test the truck on a whole tube (before bonding anything)

D's rule: do not go on until the truck passes. You need the truck, 6 bearings, 6 axles, 2 saddles, a plywood scrap (the real plank works), a dial indicator, a luggage scale or a 2 kg weight, and a 0.5 m stick. **Dial indicator, luggage scale: not on any shopping list: CHECK.**

**Without cutting or bonding a tube.** S7 keeps both 10 ft tubes uncut so they can be returned if the test fails (section 9). D's bench test cut a 1 m piece and bonded it: do NOT do that. **Rig (recommended):** the finished table, after the racking test. Screw the first 4 saddles of one tube line (x = 124, 524, 924, 1324; section 4 step 1), lay **one whole tube** in them from the end, **not bonded**; hold it down on the saddles with 2 clamps or tape. Do tests 1 to 4 on it, on the stretch x = 124 to 1324. The saddles then sit on their real stringer blocks, so the truck's vertical stiffness includes the real table support (model: 3.3 N/um in series, so the combined truck stiffness is expected to be 0.46 N/um, about 44 um at 20 N, not D's 0.53). **Alternative rig if you test before the table exists:** 2 saddles 600 mm apart screwed to a straight 2x4 at least 1 m long, no table support in the numbers.

**Returnability caveat:** tests 1 to 4 roll the truck over about 1 m of one tube. D predicts that the first passes leave a faint shiny track (Hertz estimate, plastic at about 1 N per bearing). Whether the store takes a tube back with that mark is not known: **ask at the desk when you buy the tubes** (the staff's word, not this guide's).

**Test 5 is the conflict.** It bonds the tube, runs 20 passes, parks 24 h under preload and pulls the tube up with 30 N. That can groove or glue the tube, which may make it unreturnable. Options (yours to choose): do 5 on a tube you will keep anyway and decide on IMC from tests 1 to 4 alone, or **buy a 3rd tube as the sacrificial test tube ($14.84 + tax $1.56 = $16.40; main recommends this)**. With a 3rd tube, run ALL five tests on it and leave both rail tubes unmarked. **Rig for it:** not the table (test 5 bonds the tube to its saddles): screw 2 EXTRA printed saddles (print 18 saddles, not 16) 600 mm apart on the spare piece of OSB sheet 2 (the 72 x 48 in rest), bond the third tube there, and run tests 1 to 5 on that rig; the rail saddles stay clean.

| Test | How | Expected (estimate) | Go |
|---|---|---|---|
| 1. Rolling | pull the truck with the scale along 1 m | 2 to 5 N, smooth | under 8 N, no catch at the saddles |
| 2. Rattle | 2 N up and down at the end of a 0.5 m lever, dial at the tip | under 0.3 mm | under 0.3 mm (set the preload screws, firm finger push) |
| 3. Vertical stiffness | 20 N straight down on the truck, dial on the plywood | on the table rig 44 um (0.46 N/um); on a rigid rig 14 to 40 um | under 80 um (at least 0.25 N/um) |
| 4. Tip, 10 N.m | 20 N at 0.5 m on the lever along the tube, dial at the tip; keep the tube clamped to its saddles, or it lifts | about 58 mrad for one truck | under 100 mrad |
| 5. Dent, creep, bond | 20 passes on one spot, park 24 h with preload, re-test 1 and 3, run a fingernail across the track, pull the tube up at a saddle with 30 N | shiny track 1 to 2 mm wide that stops growing; push and k within 15 % | no groove you can feel, preload within 15 %, bond holds 30 N |

If 3 or 5 fail: return the two tubes (receipt, uncut) and switch to 3/4 in rigid or IMC conduit (OD 26.7, wall about 2.3, 4 times stiffer per truck; the truck file takes `TUBE_OD`). **The IMC item and price were not read: CHECK IN STORE.**

**5/16 bolt check, do it with the first print:** a 5/16 in bolt is 7.94 mm, so it passes the truck's 8.4 mm axle slot and a 608's 8.0 mm bore (more slop than M8: 0.06 mm). But D sized the M8 x 25 head and nut to fit: the counterbore is 12.8 x 15 mm (OP) and the nut and thread end must stay inside 34 mm half-width (D's fit check: 33.5 mm, 0.5 mm to spare, PC). A 5/16 x 1 in bolt is 0.4 mm longer, and a 5/16 nylon-insert nut is taller than an M8 one (about 0.7 mm: general size, not from a listing). That may touch the 34 mm limit. Try one bolt and nut in the first printed truck before buying anything else; if it clashes, get M8 x 25 bolts and M8 lock nuts (not in S7: **CHECK IN STORE**).

## 4. Rail

Positions are table x in mm from the end of the top (the frame is flush, so frame x = table x). The sheet-A rail drawing and `layout_10ft_D.json` (rev 2) carry the same numbers.

1. **Saddles (16, 8 per tube line, y = +-41).** Centres **x = 124, 524, 924, 1324, 1724, 2124, 2524, 2924** (124 + 400 k, symmetric about 1524, the 400 mm pitch of S7). Each saddle is 40 mm long with its 2 screws at x +-12.5 mm from its centre (OP), so the screws are at 111.5/136.5, 511.5/536.5, ... 2911.5/2936.5. Each saddle lies over its own stringer block, one saddle per block: the screws are at least **73 mm from any block end or joist face** (minimum 73.4 mm at the end blocks), and the foot of the nearest saddle to a seam (x = 305 or 2743) is **160.8 mm** clear (the 124 saddle spans 104 to 144, and no saddle foot is within 160 mm of a seam). No screw is across a seam or a joist-to-block joint. Snap a chalk line at y = +-41 along the whole top first; screw 2 x #8 x 1-1/2 in bugle (32 screws) through the OSB into the block, pre-drilled 3 mm through the OSB and 9 mm into the block; **set the saddles on the line with a straightedge before the last turn.**
2. Slide 2 trucks onto each tube from the end (their spacing is in the geometry file: platform x = -72.2 and +236.0 in rev 5, carriage rev 5), lower the tube onto the saddles and bond each tube to each saddle (Gorilla epoxy, or VHB). The end stops (step 5) are open-top cradles: drop each one over its tube end after the tube is down. Tubes uncut: flush with both table ends, deburr the ends. One 0.85 oz syringe of epoxy for 16 bonds is tight: mix a little at a time, or add VHB.
3. **Straightness:** the tubes must be within 1 mm of straight over the platform's length: the plank clears the tube by only 2 mm and the trucks clear the OSB by 2 mm. They do not have to be parallel (the support rail's holes are slotted).
4. **Preload:** push each top bearing down with its 2 M3 screws until a firm finger push (20 to 30 N) moves the truck, no rattle.
5. **End stops:** one per tube end, 30 mm long, **table x 0 to 30 and 3018 to 3048** (stop and tube end flush), centred on the tube line (y 16 to 66 mm). Each stop sits on the **end joist** (x 0 to 38.1 and 3010 to 3048, full width between the rails) and is held by 2 screws at y = 22 and 60 mm. **The printed stop (`end_stop.stl`, regenerated in rev 5 by carriage; the old file had holes that stopped 2 mm short of the top) is 32 mm tall with two THROUGH holes (4.8 mm) at local y = +-19 and a 9.4 mm head pocket from the top (floor 14 mm above the table, open to the outer side face so there is no 1.3 mm wall). Nothing to drill out.** Screws: **#8 x 2-1/2 in (63.5 mm) bugle, 2 per stop, 8 for the four stops** (14 mm plastic + 11.1 mm OSB + **38.4 mm into the end joist**, about 1.5 in of thread). Pull-out estimate (NDS wood-screw withdrawal, 2850 G^2 D lb per inch, G 0.42 SPF assumed, D 0.164 in): 83 lb/in x 1.5 in = **about 125 lb (550 N) design value per screw, 1,100 N for the pair**. Load: the drive's maximum belt force is STS3215 stall torque 2.9 N.m at 12 V on the 60T pulley (pitch radius 19.1 mm) = **152 N**; use the table's assumed 200 N bump. A 200 N push at tube-axis height (30 mm) tips the stop about its outer edge with the screws 15 mm in, so the pair carries about 2 x 200 = 400 N of pull (200 N each) plus 100 N shear each: **2.8 times under the design value for a 200 N bump, 3.6 times for the 152 N stall** (the bonded tube takes some of it; the design value already carries a safety factor; G is not measured). Pilot 3 mm into the joist (pilot the OSB with the stop in place, through the holes). Behind each stop (x 38 and up) is the 9-3/4 in end stringer block on the same tube line, so a push outward on the stop is carried by the end joist backed by the block. Bumper slot 8 mm (printed; the shopper dropped the rubber bumpers). **Travel (geometry file rev 5, carriage rev 5; the file is the authority and carriage owns the numbers):** platform-centre travel **134.2 to 2750.0 mm**, pan axis 182.2 to 2798.0 mm (offset 48 mm, not measured): trucks at platform x = -72.2 and +236.0, truck 64 mm long, so 134.2 - 72.2 - 32 = 30 (stop face) and 2750.0 + 236.0 + 32 = 3018. The belt anchor bars (carriage) sit at table x 15 and 3033, over the end joists, held by 2 more screws each into the end joist at y = +-20. **Behind the table:** at the rear stop the camera head hangs 231 mm past the table end (mast post at table x -55.8, Pi box rear face about -109); the plank's front end is flush with the table end at the front stop. The captured-piece slots (geometry file) start at x about 10 on the same strips; they are clear of the stops (x 0 to 30 on the tube lines only) and the strip is flat (nail heads at the edge sunk). **Do not set anything behind the table ends (a wall, a door frame) within 250 mm.**

## 5. Carriage (rev 5, DRAFT, every item here is the agent's call; you can override any of it)

**Nothing in this section is final, built or tested.** Positions are computed by `hardware/simul_rail/tools/carriage_layout.py` (stdlib only, run it to see every clearance). The platform frame: x runs along the rail, origin = pan axis minus 48 mm (the reach scans' carriage reference: pan-axis position = c + 48); the plank spans x = -227 to 298, so it is NOT centred on the origin. The arm's pan axis is taken at x = +48 (a design choice, free from -32 to +49: see step 1; the axis-to-lug distances are CAD values from the arm's own files). **The arm faces +x at shoulder_pan = 0** (derived from `so101_long.xml` and `base_frame_spec.json`: the shoulder body is flipped 180 degrees about y, the arm extends toward base +x, and the front lug pair is the one 30.8 mm AHEAD of the pan axis). The sheets are rev 5 (C, B1, B2, D); their sources are in `docs/simul_build/src/`.

**What changed from D rev 2, and why (agent's call; the user can override).** D put the trucks at x = +-75. With the arm base flat at exactly 62 mm, the +75 truck's towers (they stand 9 mm proud, z up to 71) are under the base footprint (y +-55). No tower can be made flush either: the top bearing reaches z = 63.7. So either the 62 moves or the trucks move. Rev 5 moves the trucks to **x = -72.2 (rear) and x = +236.0 (front)**: the rear truck sits right behind the base and the servo drive goes IN FRONT of the base (the arm faces +x, so the base is at x -13.2 to 73.8). Why in front, not behind (rev 4): with the drive behind, pan-axis travel could not start below 250 mm, and reach10's scan says board 0's corner needs 197 or less; in front it starts at 182.2 and board 3 needs only 2371 (reach10, 12-08). The price: pan-axis travel is 182.2 to 2798.0 (D rev 2: 185 to 2959; platform c = 134.2 to 2750.0, 2615.8 mm), the plank grows to 525 x 150, the camera head hangs about 231 mm past the table end at the rear stop, the roll stiffness estimate is 1,993 N.m/rad on D's own model (D rev 2 gives 2,507 on the same model; the sim stayed clean down to 1,210), and **the servo and cradle now sit in the arm's forward sweep: reach10 must check the arm against that box (x 128 to 188, y -24 to 14, z 62 to 102)**. (Rev 3 had the base mirrored, facing the mast: an error, corrected in rev 4.) **Reach has NOT been re-checked on the new range: that is the "reach10" agent's job.** The alternative, a 9 mm riser under the base (base top 71), breaks the 62 mm assumption all the reach evidence uses and still does not fit the drive.

1. **Plank:** measure its thickness t. Platform top must be 62: 42 (truck flange) + t + shim, so the shim is 62 - 42 - t (about 1.7 mm for 18.3 mm plywood; 1 to 2.5 range). **Plank 525 x 150 (x -227 to 298; cut 20-5/8 in x 6 in from the 2 x 2 ft panel)**. Cut 4 tower slots 66 mm long (along x): **rear pair centred x = -72.2 (-105.2 to -39.2), front pair centred x = +236.0 (203 to 269)**; 38 mm wide on the guide rail (+y), **44 mm wide on the support rail (-y)**. Use the 1-1/2 in spade bit (three overlapping holes) then file. Everything is fixed relative to the pan axis, so the plank can slide under it without changing the pan-axis travel limits (182.2 to 2798.0 for any plank position): rev 5 puts the pan axis at frame x = 48, which is 12.5 mm from the plank centre (the plank centre is at frame x = 35.5).
2. **Trucks** at x = -72.2 and +236.0 (truck centres). Each bolts to the plank with 2 x M5 x 40 + washer into the owned M5 inserts in its flange (insert holes 7 mm, 9 deep, from OP; truck-local x = 32, y = +-27). Guide rail (+y): round holes; support rail (-y): holes slotted 5.5 x 10 mm along y. The inserts you own are "screw-in", D says "heat-set": check which, and check the 40 mm screw against the insert depth.
3. **Arm base (4 x M5, no clamps):** the real lug pattern (arm facing +x, pan axis x = 48) is **front pair (x 78.8, y +-40) and rear pair (x -23.2, y +-35)**, not +-40 for all four as the earlier guide, C and the old figures said (`base_frame_spec.json`: front pair 30.8 mm ahead of the axis, rear pair 71.2 mm behind it). The lugs sit over the tubes (y = +-41), 2 mm above them, so you cannot use through-bolts with nuts under the plank. Use your **ATHYUTH flanged screw-in M5 x 10 inserts**, which are 10 mm long and stop inside the 18.3 mm plank (8.3 mm of wood is left below them):
   - Recess each flange flush (counterbore to the flange OD and thickness, measured), or the flange lifts the frame off 62.
   - Pilot hole: the kit's typical value is 7.0 mm (**not measured**). Test on an offcut of THIS plywood first; depth 12 mm, with a tape flag on the bit.
   - Keep 16 mm or more from every plank edge and slot edge (the REAR lug inserts at x = -23.2 are exactly 16.0 mm from the rear tower slot edge at x = -39.2: this is why the rear truck is at -72.2; the front lugs at x = 78.8 are 124 mm from the front slot).
   - Screw M5 x 16 with a washer: 5 mm lug floor + at most 10 mm into the insert, never more than 8 mm past it.
   - **Pull test each insert before the arm goes on:** 600 N held for 1 minute (a 3:1 lever with a 20 kg load, or a luggage scale on a lever), under 0.5 mm creep. Why 600 N: the arm's 29 N.m stall couple over a 75 to 102 mm lug spacing gives about 190 to 390 N per lug pair (194 N per lug), and the print kit's own hybrid frame quotes 530 N per bolt. If an insert fails, fallback: M5 x 25 through-bolts with nuts in 5 mm deep, 12 mm wide pockets cut in the plank underside.
   - **Two flags:** (a) the print kit also has a HYBRID frame (6 bolts, toe clamps, 176 x 135 footprint, `docs/ANTI_TIP.md`) that does not fit a 150 mm plank: rev 5 designs for the 4-lug frame you chose. (b) **Arm facing is settled by the model** (not a question for you): +x, so the front lug pair is the one toward the front truck. The only thing left for the robot is a one-minute measurement on the real printed frame: lug-to-lug distance 102 mm (front pair 80 mm apart in y, rear pair 70 mm apart).
   - **Keep-out:** the spring post needs r = 79.6 mm around the pan axis kept clear (`base_plate.png`: "keep it clear"); its height is unknown, so rev 5 keeps everything off the platform out of that circle.
4. **Servo, pulley, idlers (rev 5, agent's call).** On the plank top, IN FRONT of the base: servo ID 7 in a printed cradle at **x 128 to 188, y -24 to 14** (servo axis x 158, y -5.1); the cradle's near edge is 0.4 mm outside the keep-out circle. Keep servo plus cradle under 40 mm above the plank: the arm faces +x and sweeps over it (reach10 to check; if the arm hits it, the fallback is rev 4, drive behind the base, pan-axis travel 250 to 2906). Under the plank: the 60-tooth pulley on the horn (flange r 21; 3.2 mm from the tube's inner edge; the hub sits against the plank underside) and two r 8 idlers at (126, +8) and (190, +8), each hung from ONE M5 x 30 bolt into one flanged M5 insert in the plank underside through a printed `idler_spacer.stl` (4 spacers; option A's bracket fork would land on the pulley flange and put a second insert under 16 mm from the front slot edge, so it is not used; belt side load about 250 N at the insert, under the 600 N pull test; fallback if it fails: a stadium plate with a second insert on the +y side). The belt runs on the centre line y = 0 at **z about 35** (the pulley hangs from the horn with no spacer; D's 25 is not used). It wraps the pulley only about 59 degrees (10 teeth), not A's 150: check the tooth engagement on the bench and add a second idler pair if it jumps. The printed cradle (`servo_cradle.stl`, 60 x 48 x 16) has **3 M4 holes** at (134, -24.6), (182, -24.6), (158, 14.4): use three of your M4 x 10 inserts. Servo plus cradle is about 39 mm above the plank if the servo body is 35 mm: a placeholder until measured (the horn pattern and pocket are still placeholders, #400).
5. **Belt anchor (new, not in any source; agent's call).** The end stop clamps one tube, but the belt is on y = 0. At each end a printed anchor post (`belt_anchor_bar.stl`, 26 x 30 x 44, with a belt cap `belt_anchor_cap.stl`) stands on the end joist BETWEEN the two tubes (y +-15; the stops occupy |y| from 16), with its clamp face on y = 0 at x = 15 (rear) and x = 3033 (front: the same part turned 180 degrees about z). Trucks never reach x < 30 or > 3018, so the post is clear. **Support (table agent, section 1 to 4): the frame is now 120 in, flush with the top, so each stop and each anchor bar sits over a 2x4 end joist (table x 0 to 38.1 and 3009.9 to 3048), full width between the rails.** The stop screws (2 per stop, #8 x 1-1/2, at y = 22 and 60) go into the end joist. The post is held by 2 x #8 x 1-1/2 at (x 15, y +-10) straight into the end joist (the belt pulls it inward, so they take shear): worst belt tension is about 150 N (servo stall 2.9 N.m / 19.1 mm pitch radius). The table agent should confirm that load path (the end joist has no block behind it at y = 0). Cut the belt LAST with 100 mm of tail at each clamp. Length about 3.0 m between clamps plus tails and the S-bend (S7 said 3.4 m): use the 5 m belt, not D's 3 m.
6. **Cable loop:** a loose loop, radius 100 mm or more, from a bungee on a post at the deck centre (D step 10). Inspect every 100 games.

**Printed parts added or changed by rev 5** (generator `hardware/simul_rail/manual/rev3_parts.py`, STLs and renders in `hardware/simul_rail/stl_d/`, checks in `parts_check_rev3.json`; PLA, no supports; every part fits both the X1C 256 x 256 and the MK3S+ 250 x 210 bed; none printed; print hours not estimated; the servo pocket, horn and body height are placeholders, #400):

| Part | Qty | Extents (mm) | Orientation |
|---|---|---|---|
| `belt_anchor_bar.stl` + `belt_anchor_cap.stl` | 2 + 2 | 26 x 30 x 44, cap 20 x 7 x 16 | base down; cap on its clamp face |
| `mast_foot.stl` | 1 | 104 x 110 x 36 | plate down, socket up |
| `mast_head.stl` | 1 | 210 x 180 x 36 | flipped, top face on the bed |
| `pi_box.stl` + `pi_box_lid.stl` | 1 + 1 | 126 x 106 x 56, lid 3 thick | front wall down; lid flat |
| `idler_spacer.stl` | 4 | 12 x 12 x 3.7 | flange down |
| `servo_cradle.stl` | 1 | 60 x 48 x 16 | pocket up |

Checked against rev 5: `truck.stl`, `tube_saddle.stl` and `pulley60_hub.stl` regenerate to the same bounds and volumes as the stored ones, so they do not change; **`end_stop.stl` DOES change in rev 5** (through holes and head pockets, section 4 step 5) (only the plank's slot positions move). The pulley is installed flipped, hub disc against the plank underside, which puts the belt at z about 35. Every plank insert meets the 16 mm rule (mast foot 20.0, idlers 19.1, cradle 21.0, rear base lugs exactly 16.0, front lugs 35.0).

**Open item H (low servo option, not adopted):** the servo cradle stands about 40 mm above the plank in the arm's forward space (the servo is 45.4 x 24.8 x 39.6 mm, from the repo's STL). Option R: hang the servo through a 46 x 25 mm pocket in the plank (x 122.8 to 168.2, y -17.5 to 7.3), horn down, top boss flush, pulley below it, belt at z about 15 instead of 35, no travel cost. Everything else above the plank ahead of the pan axis is then the 9 mm front truck towers. reach10 is comparing it with a raised carry hover.

## 6. Arm, mast, cameras, Pi, wiring (rev 5, DRAFT, agent's call; you can override)

1. **Arm:** which long arm goes on this platform is an open question (the only long arm is on Jack's rig).
2. **Mast bracket (agent's call).** Post: **25.4 mm (1 in) square steel tube, 18 gauge (1.2 mm wall), cut to 635 mm (25 in)** from a 3 ft stock length. Candidate: Everbilt 1 in x 3 ft plain steel square tube, #1007 at Home Depot (**price not read: CHECK**). It needs a cut: borrow a hacksaw from the Berkeley Tool Lending Library or buy one (price CHECK); no pre-cut length fits (1 in pipe nipples top out at 12 in; a 2x4 post breaks the arm's clearance). The post stays at x = -190 (front face x = -177.3, which keeps C's 27 mm arm clearance), so camera positions and coverage are C's: cameras at x = -365 and -215, y = +-75, z about 703.
   - **Foot:** a printed T foot, 6 mm thick: plate x -222 to -176, y +-55, plus a 32 mm wide tongue running to x = -118 between the tower slots. Four of your M5 x 10 flanged inserts at (-207, +-45), (-165, 0), (-125, 0), M5 x 16 screws (same rules as the base). The post is epoxied into a socket in the foot.
   - **Head:** printed, 210 x 180 mm, bars at y = +-75 with ribs of at least 20 mm, 6 mm plate. Print hours unknown.
   - **Stiffness (my estimate, not measured):** the tube alone with head and box masses is about 29 Hz (C's 37 Hz had a rigid foot and no head). With the foot's own compliance and the plank (insert stiffness 0.6 N/um **assumed, no source**) it is about **15 Hz**. The foot, not the tube, governs. Do not use a fixed 2 s: wait until two consecutive stills agree (0.2 px), at least 3 s, and measure the real ring-down with a tap test on the built mast.
   - **Free space:** at the rear stop (frame origin c = 134.2, pan axis 182.2) the post stands at table x = -55.8 and the cameras at x = -230.8 and -80.8: about 231 mm of the camera head and 125 mm of the Pi box hang past the table end (the table agent should check there is a clear 235 mm behind the table end). Keep that clear.
3. **Cameras:** one stereo pair per board row, matching models; the lens must give about 81 degrees along the 1920 px axis at z 700. Calibrate each pair after mounting; capture stills with the arm parked.
4. **Pi, hub, buck, fuses (agent's call).** One printed vented box strapped to the REAR face of the post at z 75 to 175 (printed `pi_box.stl` + lid, 126 x 106 x 56: x -258.7 to -202.7, y +-63, z 75 to 181, hanging 31.7 mm past the plank end at x -227, in the arm's pan dead zone). It holds the Pi, the powered USB 3 hub, the 12 to 5 V buck, the bus board, the fuses and the junction. Interior about 115 x 105 x 40 mm, still to be confirmed with the real hub (CHECK). No plank pocket (impossible: the tower slot is there).
5. **Power (agent's call): ONE 12 V supply, 12.5 A (150 W) or more.** This honours your one-supply ask. The arm's own 12 V 5 A supply stays spare. Sheet D has the details:
   - Current budget at 12 V (estimates, none measured). STS3215 stall current is **2.7 A at 12 V, no-load 0.2 A, stall torque up to 30 kg.cm** (Waveshare ST3215 wiki, read 12-08; Seeed's page gives no current figures; the repo's 2.7 A also comes from distributor listings, not the Feetech datasheet). Typical 4.7 A (arm 3.4 + servo 7 0.23 + Pi, hub and cameras 1.1). **Worst 8.3 A assumes TWO arm servos stalled at once** (shoulder_lift + elbow, 2 x 2.7 = 5.5 A, the pair the 80 percent overload latch allows) **plus servo 7 at its 600/1000 torque limit (1.7 A) plus 1.1 A.** If three arm servos stalled together it would be 11 A: a 12.5 A supply covers that at 88 percent, a 10 A one would not.
   - Loop wire: **2.5 mm2 (14 AWG) fine-stranded silicone pair**, about 4 m round trip: 0.46 V drop at 8.3 A, 0.26 V typical. C's 0.5 mm2 would drop 2.28 V at the worst case (too much); 1.5 mm2 0.76 V. Not drag-chain rated: inspect every 100 games.
   - Fuses (sized so the worst case 8.3 A uses 66 percent of a 12.5 A supply and 55 percent of F1): **F1 15 A blade at the supply end** (14 AWG is good for far more than 15 A, so the cable is protected), F2 7.5 A arm, F3 5 A servo 7 (stall 2.7 A), F4 3 A buck, in the box. XT60 connectors at both ends of the loop (30 A rated). Never hot-plug the loop live.
   - Do NOT run the total through the arm board's barrel jack: it gets its own lead (F2), and servo 7 gets its own power lead (F3).
   - With one supply, **A page 6.5b's V+ isolation does NOT apply: do not cut servo 7's V+ and do not meter for it.** There is no second supply on the platform.
   - E-stop: **optional, not in the first build** (main, 12-08). The person at the power switch is the gate, as on Jack's rig. If added, put it in the F2 and F3 branches only (a switch in the main feed also cuts the Pi: hard power-off of an SD card). Candidate listing: see the order table (CHECK until a listing is read).
   - Rejected: C's 24 V feed plus a 24 to 12 V buck on the platform (an extra 10 A buck for no gain at 4 m).
6. **Who drives the arm bus (agent's call): the Pi on the platform**, as the team decided in #431 (OPEN, 12-03: Pi 4 on the carriage runs the robot, only the 12 V pair crosses the loop); PR #436 (merged) serves YOLO and DINOv2 from the laptop to the Pi. A laptop-driven USB bus would need about 4 m of drag-rated active-extension cable (USB 2.0 passive is out of spec past 5 m) and would stall the arm if it hung. Wi-Fi carries only non-real-time traffic (stills, commands, voice). Bandwidth: 4 board cameras in MJPEG 1080p15 are about 80 Mbit/s plus the wrist camera, below a powered USB 3 hub on a Pi 4. The Pi speed test in #431 is pending; its fallback (planner on the laptop, Pi as servo server) uses the same wiring.

## 7. Markers, boards

- **ChArUco** (CH, DRAFT): dictionary `DICT_4X4_250`; tile 3 x 6 squares, 30 mm squares, 24 mm markers = 90 x 180 mm, two tiles end to end per panel (90 x 365). Panels N1 to N3 and S1 to S3 go in the 3 gaps of each row, centred on the board depth (sheet A). Print 100 % on Letter or A4, matte, check the 100 mm ruler bar to 0.3 mm, spray-glue flat, laminate matte. 16 tiles: 12 in the gaps, 4 on the captured-piece side table (place NOT SPECIFIED). The 10 ft table leaves 313 mm at each end, where CH (written for 8 ft: 8.2 mm) says "no room": CH's fallback of end-face tiles is no longer needed, but nothing places tiles there yet. Mapping by bundle adjustment from the cameras (CH section 3): software draft.
- **Boards:** 4 boards per row, **20 in (508 mm) footprint, 57 mm squares, 26 mm border**, centres at x = 567, 1205, 1843, 2481 (S7 7.1; RS board_centres), near edge **75 mm** from the rail line, 130 mm gaps, 26.6 mm table spare on the far side. 2 ft (610 mm) boards do not fit: -75 mm over the edge and out of the arm's reach (SIMUL_TABLE_BUILD section 2). Give the boards **corner stops or tape marks** (CH: 20 mm free each side of a panel; plop-and-play #429).
- **Clocks: none.** User rule 12-05: "stop worrying about clocks globally. nuke it."
- **Captured pieces:** orderly slots on the table (user, 11-25: "we don't need a bin or a bucket, just place them orderly on the table"; #324). **Slot positions on the 10 ft table are NOT SPECIFIED**: the sources' candidate slots (`graveyard_slots_Bwood.json`) were computed for the old 8 ft B-wood layout.

## 8. First power-on and tests (software is still draft)

1. **Servo ID 7 alone on the bus** (set the ID with only that servo connected; arm unplugged).
2. Mount, then home by stall: `src/robot/carriage_driver.py` homes at 15 mm/s with a gentle torque limit against the end stop (arm stowed first). **Set `stroke_mm` for this table: the default is 2300 and D says about 2350; the platform-centre travel here is 2616 mm in rev 5** (134.2 to 2750.0; D had 137 to 2911). Never run on hardware without your say-so.
3. Carriage moves: short jogs first, watch the belt S-bend, the cable loop and the clamps at both ends.
4. Measure roll stiffness at 10 N.m about the beam line on the built platform (rev 5 estimate 1,993 N.m/rad on D's model, D rev 2 was 2,507; the sim stayed clean down to 1,210). Also tap-test the mast (estimate 15 Hz, not 37)..
5. **Across-mode ring-down (table, about 6.6 Hz in the model, NOT measured; do this before any game).** Phone accelerometer (or the camera's own image jitter) on the OSB mid-span, on the long side.
   - **a. After a carriage stop:** move 500 mm at the planned acceleration, stop, record 5 s. **b. After an arm move:** one pick-and-place excursion, stop, record 5 s. Repeat each 3 times; use the worst.
   - **Read:** the ring frequency (expect 5 to 8 Hz) and the time t until the peak amplitude stays under **0.5 mm** at the board (the across criterion). For a frequency f and amplitude A0 at the stop, t = ln(A0/0.5 mm) / (zeta x 2 pi f); the measured envelope is better than this formula.
   - **Pass:** t is **1.0 s or less** after the carriage stop and after an arm move, 3 of 3 runs, with the 2 extra braces fitted.
   - **If it fails:** first lower the carriage acceleration (halve it, rerun); if still over 1.0 s, add a brace (the racking fallback in section 2: 6 spare brace lengths from the 15th board); if still over, report it: do not just lengthen the wait.
   - **Software settle wait = 1.5 x the worst measured t, rounded up to 0.1 s, and never below 0.5 s.** It replaces the "wait 2 s" rule (which came from the 37 Hz mast). Re-measure after any change to the table, platform or arm payload.
6. Hold at power-off and end-stop repeatability: unmeasured (#400).

**What is still draft and blocks games on the rail:** PR #481 `railctl` (carriage interface, belt error model, closed-loop `move_to`; `RealCarriage` needs `user_approved=True`; its `rail_stops.py` hard-codes the 8 ft table: TABLE_LEN 2438.4 mm and 92 in tubes), PR #482 charuco (localiser and mapping, never run on real frames), and the rail-aware planner (#220: stop per move and carry hop). **Until those land the rail is not usable for games.**

## Tools you need

Drill/driver (Berkeley Tool Lending Library), hammer, tape, square, 48 in straightedge or level, clamps, hacksaw (borrow, for the mast post) and a saw only if the store refuses cuts, 1-1/2 in spade bit (bought), screwdrivers, side cutters, wire strippers, crimper, multimeter, steel rule or calipers (print scale), spring scale or luggage scale to 50 N, 0.5 m stick, 2 kg weight, **dial indicator (not on any list: CHECK)**, soldering or heat-shrink for the servo-bus branch, M5 and M4 pilot-size test scrap (and an offcut of the plank for the insert pull test). A tubing cutter is **not** needed (tubes uncut).

## Inconsistencies

Every conflict found between D rev 2, S7 and the other sources, with the resolution used in this guide and its source. None is merged silently.

| # | Topic | D / other source says | S7 / other says | Resolution here | Source |
|---|---|---|---|---|---|
| 1 | Axles | M8 x 25 bolts + M8 nylon lock nuts (26) | 5/16-18 x 1 in bolts + nylon lock nuts (shopper swap) | Buy S7's; test-fit one in the first printed truck. 5/16 (7.94 mm) fits the 8.4 mm slot and the 8 mm bearing bore, but the 0.4 mm longer bolt and taller nut eat the 0.5 mm margin to the 34 mm limit. Fall back to M8: CHECK IN STORE | D, parts_check_d.json, OP, S7 7.2 |
| 2 | Bearings | 26 (24 + 2 idlers); yaml 30 | S7 7.4: 30 needed, buys 40 | 26 used; 40 bought gives spares | D, yaml, S7 7.4 |
| 3 | Belt | 3 m; stroke about 2.4 m | 5 m; about 3.4 m needed | 5 m (3 m is too short for 3048 mm of tube plus the S-bend and tails) | D, S7 7.1, 7.4 |
| 4 | Saddles | 7 per tube (8 ft yaml, 14 total) | 8 per tube, 400 mm (16 total); D print table also says 16 | 16, 8 per tube at x = 124 + 400 k, each over its own stringer block (section 4 step 1); checked by `table_layout.py` | yaml, D, S7 7.1 |
| 5 | Tube length | cut to 92 in (8 ft step 5) | uncut 10 ft, flush both ends | uncut | D step 5, S7 7.1 |
| 6 | Travel | about 2.4 m between stops; `stroke_mm` 2300 (driver default) / 2350 (D step 11) / 2290 (A) | platform-centre travel 137 to 2911 = 2774 mm; belt 3.4 m | **Rev 5 (trucks moved, drive in front, agent's call): platform c = 134.2 to 2750.0 = 2615.8 mm; pan axis 182.2 to 2798.0**: set `stroke_mm` 2616; RS limits still say 184.7 to 2253.7 (8 ft). Section 4 step 5 and sheet A belong to the table agent and must quote the rev 5 numbers. | S7 7.1, RS, carriage_driver.py, carriage_layout.py |
| 7 | Board centres vs stops | #345 scans used the 8 ft limits (board 1 centre 262.2 mm) | 10 ft: board 1 centre 567, station 397 | scans extrapolated by +353 mm of end travel: see reach status | #345, S7 section 6 |
| 8 | Plank | D: 450 x 150 mm | S7 7.2: 23/32 in 2 x 2 ft panel cut to 17-3/4 x 6 in | same thing (450.85 x 152.4 mm); no conflict | D, S7 |
| 9 | Saddle screws | M5 x 16 into table inserts | #8 x 1-1/2 in bugle wood screws (32) | #8 wood screws, the table is wood | D step 3, S7 7.2 |
| 10 | M5 for trucks | 8 x M5 x 40 into "heat-set" inserts | M5 x 40 pan head (8) + 8 washers; owned inserts are "screw-in" | use S7's screws; check insert type and depth | D, yaml, shopper note |
| 11 | M3 screws | M3 x 8 grub screws (16) for preload | shopper substitutes M3 x 8 button head (true grubs not found) | button head cap screws: check they push the bearing slot as a grub screw does | D, final_list.md |
| 12 | Shims | 1 per truck | yaml: 8 rings | one ring per truck bolt (8) | D step 7, yaml |
| 13 | Tube cutter | needed to cut 92 in | tubes uncut, no cutter | none bought | S7 7.2 |
| 14 | "Do not buy until bench test passes" | D step 1 | S7: one store trip, buy all | one trip; keep receipts, tubes uncut and unbonded until tests 1 to 4 pass | D, S7 7.5 |
| 15 | Bench test vs return | D: cut a 1 m piece and bond/groove it | S7 7.5: tubes stay uncut for return | whole-tube test, no bonding; test 5 conflict raised in section 3 | D, S7 7.5 |
| 16 | Rail butt joint | S7 7.1: rail piece butted on a joist | S7 joist positions put the joint 1-3/8 in off the joist at 90-1/8 in | **Fixed:** frame 120 in flush with the top, rail = 92-1/4 + 27-3/4 in, rail B turned end for end so the joints are staggered (92-1/4 and 27-3/4), the joists at 92 and 28 in moved 1/4 in to centre on them; 21 in sister on the outside (section 2 step 1) | S7 7.1 (its own conflict) |
| 17 | ChArUco layout | CH: written for 8 ft, 8.2 mm end margin, "table is full" | 10 ft: 313 mm each end | panels in the gaps as CH; end margin free; side table still unplaced | CH, S7 |
| 18 | Power | D step 11, user: servo 7 on the arm's supply | A 6.5, 6.5b: servo 7 on its own 12 V 3 A, V+ cut; C: 24 V feed and bucks | ONE 12 V supply of 12.5 A or more, 15 A fuse at the supply end, no V+ cut (rev 5; agent's call, the user can override; sheet D, section 6.5) | A, C, D, carriage |
| 19 | Wire gauge | D step 10: 12 V pair | C: 12 V in 0.5 mm2 over 4 m drops 2.28 V at 8.3 A | 14 AWG (2.5 mm2) fine-strand silicone: 0.46 V at 8.3 A (rev 5, agent's call) | C, D |
| 20 | Servo cradle position | C: x -140 to -80, y -24 to 14 | D trucks at x = +-75, slots 44 wide on -y | rev 5 moves the trucks (-72.2 and 236.0) and puts the cradle IN FRONT of the base at x 128 to 188 (outside the r 79.6 keep-out), pulley under the plank, idlers at x 126 and 190 (agent's call). Cradle holes become M4 (placeholders). NEW RISK: the arm sweeps over it. | C, D, carriage_layout.py |
| 21 | Pi pocket | C alternative: pocket x -75 to -9 in the plank | D tower slots at x -108 to -42 | impossible; Pi goes in a box on the mast post (row 22) | C, D, derived |
| 22 | Pi box | C: box 100 x 70 x 35 | C: footprint x -212 to -156, y +-28 (56 x 56) | one printed vented box (`pi_box.stl` + lid, 126 x 106 x 56) on the post's rear face, x -258.7 to -202.7, y +-63, z 75 to 181; interior about 115 x 105 x 40 (confirm with the real hub: CHECK) | C, rev3_parts.py |
| 23 | Mast bracket | C: plate rear edge x = -150, bracket x -215 to -150 | D plank rear edge x = -225 | printed T foot, 4 M5x10 inserts, post 1 in square tube 635 mm; stiffness about 15 Hz, not 37 | C, D, carriage |
| 24 | Arm base bolts | C: M5 through holes with nuts below, or flanged inserts | lugs over the tubes, 2 mm clearance | owned ATHYUTH M5 x 10 inserts, recessed flush, M5 x 16 screws, pull test 600 N | C, D, derived |
| 25 | Tower height | D: platform top 62 mm | D: towers 9 mm above the plank under the base footprint | base cannot lie flat on the +75 truck's towers (top bearing 63.7, towers 71): trucks moved out of the base footprint (rev 5) | D, carriage_layout.py |
| 26 | Belt anchor | D step 8: clamps on the end stops | end stop 30 x 50 clamps one tube; belt is on y = 0 | printed post `belt_anchor_bar.stl` (26 x 30 x 44) + cap on the end joist between the tubes, 2 x #8 x 1-1/2 into the joist (rev 5; the table's flush frame removed the overhang problem) | D, parts yaml, table agent |
| 27 | Belt clamps and idlers | D lists them | D's print table has no files for them | anchor post and cap: new (`rev3_parts.py`); idlers hung on `idler_spacer.stl` (x4) + one M5 x 30 bolt each; option A's bracket does not fit (pulley flange, 16 mm rule) | D, A, rev3_parts.py |
| 28 | Software table size | RS: 4 x 8 ft table, 92 in tubes | 10 ft table | RS must be updated before it plans on this table | RS, S7 |
| 29 | Board 4 reach | S7 section 6: "no #345 scan yet" | #345 12-06: "board 4 never binds" (row 2, 8 ft limits) | trust only for the 8 ft limits; not computed for the 10 ft table | S7, #345 |
| 30 | Arm base lug pattern | guide, C and the old sheets: y = +-40 for all four lugs | repo: `build_rail_parts.py:148`, `option_c_plan.py:29`, `base_frame_spec.json`: (17.2, +-40) and (119.2, +-35) | repo values used | repo |
| 31 | Belt height and wrap | D/C: belt about 25 mm above the table; A: wrap about 150 degrees | rev 5 geometry: pulley hangs from the horn, belt at z about 35; wrap about 59 degrees (10 teeth) | rev 5 values; bench-check tooth engagement | carriage_layout.py |
| 32 | Print kit hybrid frame | `ANTI_TIP.md`: 6 bolts, toe clamps, 176 x 135 footprint | user: 4 x M5, no clamps; plank 150 wide | designed for the 4-lug frame; the hybrid does not fit the plank | ANTI_TIP.md |
| 33 | Arm facing | guide: arm faces +x; rev 3 drew the front lug pair at x = 17.2 (facing -x: my error) | `so101_long.xml` + `base_frame_spec.json`: at pan 0 the arm extends toward base +x; the pair 30.8 mm ahead of the pan axis is y +-40, the pair 71.2 mm behind is y +-35; the sim convention is arm +x | SETTLED: faces +x (rev 4); only a one-minute lug-spacing measurement remains in #400 | base_frame_spec.json, so101_long.xml |
| 34 | Base to servo clearance | none | spring-post keep-out r 79.6 about the pan axis, height unknown | cradle placed outside it (0.4 mm margin), now in front of the base (rev 5) | base_plate.png |
| 35 | Nail count | S7 7.2: about 170 nails, 3 boxes of about 60 | a schedule for the 10 ft frame and top (section 2 step 7) needs 346 | **6 boxes** (+$22.11; a 7th if a box holds under 58); count per box CHECK | S7 7.2, table_layout.py |
| 36 | Frame length and top overhang | S7 7.1: frame 116-1/4 in under a 120 in top, 1-7/8 in overhang each end | edge nails 3/8 in in land over air; stops and belt anchors sit on bare OSB (carriage found this) | frame 120 in, flush; end joists under the stops | S7 7.1, carriage |
| 37 | Corner legs and along braces | S7 7.1: legs in the inside corners; 8 braces (4 across, 4 along), along-rail attachments NOT SPECIFIED | a 15 in brace on the rail face cannot clear the seam joist at 12 from a corner leg (joist ends butt that face from z 26 to 29-1/2) | corner legs against the seam joists (x 12-3/4 to 16-1/4); 10 braces (the 2 spares go across on the middle legs from the start), specified in section 2 step 5; geometry checked at both ends, not built | table_layout.py brace_fit |
| 38 | Racking criteria | S7: 0.5 mm along and across, 1 mm sag | model: 0.09 along, 0.32 across (0.48 with only 4 across braces), 0.15 sag; 0.79 sag with no middle legs | along 0.5, across 0.5, sag 0.5 mm (section 2 step 8): S7's 1 mm sag would pass a table with no middle legs; across 0.5 is kept because the 2 spare braces are fitted up front | table_model.py |
| 39 | Mid-table dimensions | S7 7.1: 2 mid legs 'at the centre'; 75 kg table | 14-1/2 in end legs; mass 91 kg without boards, 107 kg with | mid leg against the joist at 60; mass from the lumber list | table_model.py |
| 40 | Parts yaml | `simul_table_parts.yaml` is the 8 ft table (7 saddles per tube at 70..2272, 92 in tubes, 8 boards, 2 boxes of nails, 18 cuts, tube cutter) | this guide | the yaml is stale and NOT updated here; regenerate it from the frozen geometry | yaml |
| 41 | Table top height | `layout_10ft_D.json` table_top_z_world 737 | legs 29-1/2 in + 7/16 in OSB = 29-15/16 in = 760.4 mm above the floor | height above the floor is 760 mm (a sim world offset may differ: geom10 to confirm it is only an offset) | S7 yaml, geometry file |
| 42 | S7 section 6 overhang numbers | 'cut 405 mm off a 10 ft tube for 150 mm of overhang' | 3048 - (2337 + 300) = 411 mm (and 111 for 300 mm, not 105) | superseded by the 10 ft table; noted only | S7 section 6 |
| 43 | End stop bore | table agent: the stop's bore is closed, so trucks slide on from the tube end before the stops go on | `stl_d/end_stop.stl` regenerated by `rev3_parts.py`: the bore (r 11.9 at z 30) breaks through its 32 mm top (open on top) | fit the stops after the trucks either way; **Confirmed by table: open-top, drop it over the tube after the tube is down (section 4 steps 2 and 5).** | end_stop.stl |
| 44 | Rail splices at one station | S7: both rails 92-1/4 + 24 in, joints at the same x | both joints at 92-1/4: model right end 1.4 mm (spring) to 5.7 mm (hinge) soft under 500 N | rail B turned end for end: staggered, 1.0 mm at both ends (section 2 step 1) | table_model.py |
| 45 | End stop screws | guide (my first draft): #8 x 1-1/2 in through the stop into the end joist | `end_stop()` was 32 mm tall, holes blind 2 mm below the top; 38 mm screws reach 6 mm into the OSB | **Fixed in rev 5 (carriage, main's call: no drilling a printed part): through holes + 9.4 mm head pocket from the top (floor z 14); #8 x 2-1/2 in, 38.4 mm into the joist, about 550 N design pull-out per screw vs 200 N per screw at a 200 N bump.** Screw is not on the list yet: CHECK IN STORE | option_d_parts.py, `end_stop.stl` |
| 46 | S7 section 6 station numbers | '93 mm short' of the limit (8 ft table, board 1 station 92) | the same paragraph's 10 ft comparison says the 8 ft table is '77 mm SHORT' | superseded by the 10 ft table; the two numbers disagree | S7 section 6 |
| 47 | Yaml tube length | yaml H04: tubes cut to 92 in at home | yaml H05: cutter to cut the 2 tubes to 96 in each | 8 ft yaml, stale (inconsistency 40) | yaml |
| 48 | Yaml nail count | yaml H06: 88 nails for the 8 ft table, top 12 | a 6 in edge schedule alone is 48 nails for a 4 x 8 top (56 for the 120 x 48), so 12 is short | 8 ft yaml, stale | yaml |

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
5. **Power (answered by the agent's call, user can override):** one 12 V supply of 12.5 A or more (Mean Well LRS-150-12 read at $29, stock unconfirmed), 14 AWG loop, F1 15 A at the supply, no V+ isolation (section 6.5). Do you accept? Do you want the optional e-stop?
6. **Layout and bus (answered by the agent's call, user can override):** trucks moved to x = -72.2 and 236.0 (arm faces +x), drive IN FRONT of the base, Pi box on the mast post, the Pi runs the arm bus. **Accept the cost** (pan-axis travel 182.2 to 2798 instead of 185 to 2959; roll estimate -20 percent), or raise the base to 71 mm instead? reach10 must confirm reach on the new range.
7. **Boards:** which eight, given the HOLD? Your two 57 mm boards: what is their footprint (the table assumes 508 mm)?
8. **Mast steel:** DECIDED by main 12-08: borrow the hacksaw from the Berkeley Tool Lending Library. Rev 5 uses a 3 ft stock tube cut to 635 mm.
9. **Captured-piece slots** and where the 4 spare ChArUco tiles go.

## What is NOT known / not tested

- Nothing is built, printed, bought or tested. Every stiffness number (1,993 N.m/rad roll in rev 5, 12.5 Hz and 5.4 Hz frame (re-run), 15 Hz mast with foot compliance assumed) is an estimate; the table's sway, sag, tipping and end-cantilever numbers were re-run through `table_model.py` for the 10 ft frame (91 kg, 12.5 Hz along, 5.4 Hz across: section 2 step 8; its inputs are assumptions, the racking test is the check).
- Truck geometry never printed; 2 mm clearances (plank over tube, truck over OSB); EMT wall 1.07 mm and OD 23.4 mm are nominal (measure).
- Servo horn pattern and cradle pocket (placeholders, #400); printed GT2 teeth; holding torque at power off; real arm offset (+48 mm?); real end-stop error of the ChArUco localiser.
- Reach on the 10 ft table (see above): kinematic, extrapolated, no executed slides.
- Not in any source: real pan-axis position (+48 assumed), spring-post height, insert pilot size and holding load, belt anchor strength on the end joist, servo cradle, pulley hub and horn patterns, hub/buck/supply models, bus adapter model, camera models, captured-piece slots, hours per print.
- Software: PR #481, #482 and the rail-aware planner (#220) are drafts; RS knows only the 8 ft table.
- No price in this guide is an estimate: everything not read from a listing says CHECK.
