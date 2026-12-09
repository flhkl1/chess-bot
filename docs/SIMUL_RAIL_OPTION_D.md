> **Superseded for the build by docs/SIMUL_BUILD_GUIDE.md (#591, tracked in #593); this doc is history.**

# Simul rail, option D: wheels on conduit (the MPCNC pattern). Build manual, DRAFT

DRAFT: not built, not tested, nothing ordered. **Revision 2 (2026-12-05, inboard and low):** rails moved in to y = +-41 and the truck made 34 mm half-width, so the boards' near edge is 75 mm and the platform top is 62 mm (both the same as A and C). While doing this I found and fixed two faults in revision 1: the old clips would have blocked the trucks (a clip every 400 mm cannot be passed by a truck that wraps the tube), and one bearing sat 1.7 mm below the table. Every price and size is an ESTIMATE. The numbers come from `hardware/simul_rail/manual/option_d_model.py` (estimates from textbook formulas, not measurements). Decided by the user, 2026-12-05: the table mechanism must cost $50 to $100 and be simple: wheels, a wooden platform, stability.

**What it is:** two steel conduit tubes (3/4 in EMT, 10 ft) lie on the table, 18 mm up on printed saddles (every 400 mm). Four printed trucks, each holding six 608 skate bearings that wrap the tube, carry a plywood platform. The arm bolts to the platform. A second STS3215 servo (the arm's own bus) pulls the platform with a belt. Positions come from vision (the cameras on the platform and the ChArUco markers on the table, plus the wrist camera), so the mechanism only has to move roughly and sit still. This is the pattern of V1 Engineering's Mostly Printed CNC (MPCNC); I could not fetch its pages from here, so I did not check its numbers.

![layout](simul_rail_option_d.png)

## Result first

| | Option D |
|---|---|
| **Mechanism cost** | **about $95 with your own PLA, $108 with filament bought** (servo $25 of it). Estimates, +-15 percent. |
| **Vision system (listed separately)** | **about $146:** 2 new cameras $60, mast $40, Pi accessories $46 (see `SIMUL_RAIL_OPTION_C.md`) |
| **Near edge of the boards** | rails at y = +-41 plus the truck's 34 mm half width: **75 mm from the beam line, the same as A and C.** The platform is 150 wide (+-75) so it never overhangs a board. |
| **Arm base height** | **platform top exactly 62 mm above the table, the same as A and C:** 18.3 mm plywood on top of a 42 mm truck flange, plus a 1 to 2.5 mm shim chosen from your plywood's measured thickness. The reach evidence at 62 mm holds. |
| **Roll stiffness** (about the beam line) | **trucks alone 3,590 N.m/rad (4 trucks, rails 82 mm apart); with the plywood's own twisting about 2,600 N.m/rad** (estimates; the plank term assumes plywood G = 0.6 GPa). At a normal move's 3 N.m the twist is about 0.6 mm at 0.5 m. The sim's executed hops stayed clean down to 1,210 N.m/rad (#345). If the bench test measures under 3,000 and you want the margin: 3/4 in IMC conduit gives about 5,600 (+$25). Compressed side only: 1,800 (trucks). (Revision 1 said 7,600; it left out the plank and had rails at +-60.) |
| **Tube dent** | a 608 race on a thin conduit wall can make a faint groove on the first passes (Hertz estimate: plastic at about 1 N per bearing). Similar MPCNC builds run 608s on 3/4 in EMT, so I expect a shiny track, not damage; bench test 5 measures it. |

## Bench test first ($8 to $15)

You need: 1 m of the conduit (cut it from a 10 ft piece you will use anyway), 2 printed saddles, **1 printed truck** with 6 bearings and M8 bolts, a plywood scrap about 300 x 150 mm, a dial indicator, a luggage scale or a 2 kg weight, a 0.5 m stick or the plywood as a lever. Screw the 2 saddles 600 mm apart to a workbench or the deck, lay the tube on them (truck already on it) and bond it (step 5). Bolt the plywood on top of the truck with 2 M5 bolts into its heat-set inserts (with the shim: platform top = 62 mm above the bench, check it).

| test | how | expected | go |
|---|---|---|---|
| 1. Rolling | pull the truck with the scale along 1 m | 2 to 5 N to keep it moving, smooth | under 8 N, no catch at the saddles (the saddle sits in the truck's channel) |
| 2. Rattle | 2 N up and down at the end of a 0.5 m lever, dial at the tip | play under 0.3 mm | under 0.3 mm (set the preload screws, firm finger push) |
| 3. Vertical stiffness | 20 N (2 kg) straight down on the truck, dial on the plywood | 14 to 40 um (0.5 to 1.4 N/um) | at least 0.25 N/um = under 80 um at 20 N |
| 4. Tip, 10 N.m | 20 N at 0.5 m on the lever along the tube, dial at the tip, then compute the angle | about 58 mrad (3.3 degrees) for ONE truck; two trucks 150 mm apart are about 70 times stiffer | under 100 mrad |
| 5. Dent, creep and bond | roll 20 passes over the same spot, park it 24 h with the preload on, then re-test 1 and 3 and run a fingernail or a straightedge across the track; pull the tube straight up at a saddle with 30 N | a shiny track 1 to 2 mm wide that stops growing; push and k within 15 percent; the bond holds | no groove you can feel at the end, preload within 15 percent, bond holds 30 N |

If 3 or 5 fail (or the built platform's roll stiffness measures under 3,000 and you want more): use 3/4 in rigid or IMC conduit (OD 26.7, wall about 2.3: the script gives 2.2 N/um per truck, 4 times stiffer and a harder track); the truck file takes `TUBE_OD`.

## Parts (estimates; no listing could be read from here, so the links are store searches, not product pages)

| item | qty | est. USD | where / what to search |
|---|---|---|---|
| EMT conduit 3/4 in x 10 ft (steel, galvanised) | 2 | 14 | Home Depot or Lowe's: "3/4 in. x 10 ft. EMT conduit" (about $6 to 9 each). Measure the OD (23.4 mm nominal). |
| 608 skate bearings, 608-2RS | 26 (24 trucks + 2 idlers) | 12 | Amazon: "608 skateboard bearings 20 pack" (two packs) |
| M8 x 25 bolts + nylon-lock nuts | 26 | 7 | hardware store |
| M3, M4, M5 screw assortment (stainless), washers | 1 kit | 10 | M5 pan-head x 16 for the saddles (32 screws into table inserts, or #8 wood screws if the table is wood), M5 x 40 for the platform (8, into heat-set inserts in the trucks: the kit's M5 inserts, which has 30), M3 x 8 grub screws (16) for the preload, M3 x 10 for the pulley |
| 3/4 in plywood 450 x 150 mm (real thickness about 18.3: measure) | 1 | 3 | an offcut; you also cut 4 slots 38 x 66 mm for the truck towers |
| structural adhesive or 2-part epoxy (or VHB tape strips) | 1 | 6 | bonds the tubes to the 16 saddles |
| STS3215 12 V servo (the arm's model, ID 7 on its bus) | 1 | 25 | same listing as the arm's servos (about $25) |
| GT2 6 mm belt, 3 m | 1 | 10 | Amazon: "GT2 timing belt 6mm 3m" |
| rubber bumpers, bungee cord, 3-pin servo cable 3 m | 1 set | 8 | hardware store / Amazon |
| PLA filament, about 650 g (trucks about 115 g each, saddles about 9 g each) | 1 | 13 | skip if you own it |
| **Mechanism total** | | **108** | $95 without the PLA |

## Print files (`hardware/simul_rail/stl_d/`, X1C bed: all fit; checks in `parts_check_d.json`; PLA, 5 perimeters, 40 percent infill, trucks 60 percent: PETG if you have it, PLA creeps)

| file | qty | size (mm) | note |
|---|---|---|---|
| truck.stl | 4 | 64 x 68 x 69 | bore 27.6 for the tube; 2 rows of 3 bearing windows at 90, 210 and 330 degrees (nothing straight below), rows 36 mm apart; M8 x 25 axles on the tangent with counterbores for head and nut; the top bearing of each row sits in a slot with 2 M3 preload screws; a 34 mm wide tower goes up through the plywood; flange 12 mm above the tube axis with 2 M5 heat-set insert holes (x = 32, y = +-27); a 17 mm channel under the tube for the saddle |
| tube_saddle.stl | 16 | 40 x 13 x 20 | a 13 wide web with a cradle for the tube, 2 M5 counterbores; screwed to the table BEFORE the tube goes on, then the tube is bonded to it |
| end_stop.stl | 2 | 30 x 50 x 32 | clamps on the tube at each end, 8 mm slot for a rubber bumper: homing stops here |
| pulley60_hub.stl | 1 | 42 x 42 x 12 | GT2-like 60 tooth pulley (pitch 2 mm, 120 mm of belt per turn), bolts to the servo horn with 4 x M3 (PLACEHOLDER pattern: measure the horn). **Printed teeth are untested: print a 10 tooth strip and try the belt first.** |
| servo_cradle.stl | 1 | 60 x 38 x 21 | already in `hardware/simul_rail/stl` (option A); the pocket and holes are PLACEHOLDERS until the servo is measured (#400) |

## Build steps

1. **Bench test** (above). Do not buy the rest before 1 to 5 pass.
2. **Print** 4 trucks, 16 saddles, 2 end stops, the pulley, the cradle.
3. **Mark the table** (the deck of 2x4s, or any flat table): two lines 82 mm apart (rails at y = +-41), 3 m long. Screw a saddle every 400 mm (8 per rail): M5 x 16 pan-head into your M5 inserts, 2 per saddle, heads in the counterbores; mark and pre-drill the inserts as in the A manual page 1.5 to 1.6 (test pilot sizes on scrap first).
4. **Assemble the 4 trucks:** 6 bearings each on M8 axles (the nut snug, the bearing must spin freely), the 3 bearings of a row at 120 degrees; leave the M3 preload screws loose.
5. **Lay the tubes:** slide 2 trucks onto each tube from the end (150 mm apart; they roll over the saddles in their channel), lower the tube with its trucks onto the saddles and bond it to each (a bead of adhesive or epoxy, or a VHB strip; let it cure). Check with a straightedge: the tubes should be within 1 mm of straight over the platform's length, because the plank clears the tube top by only about 2 mm; they do not have to be parallel (step 7).
6. **Preload:** push each top bearing down with its 2 M3 screws until the truck needs a firm finger push to slide (20 to 30 N), no rattle.
7. **Platform:** 3/4 plywood 450 x 150. Measure its thickness t; cut a shim (washers or a printed ring) of 62 - 42 - t mm (1 to 2.5 mm) to go between each truck flange and the plywood. Cut the 4 tower slots (38 x 66 mm; 44 mm wide on the SUPPORT rail so the trucks can float 3 mm in y). Trucks at x = +-75 from the platform centre, so the arm base lugs sit right above them. Bolt each truck with 2 M5 x 40 into its heat-set inserts (round holes on the GUIDE rail (+y); slotted 5.5 x 10 mm along y on the SUPPORT rail (-y), so tubes that are not exactly parallel cannot bind). The platform top ends up at 62 mm, its underside 2 mm over the tube; the 4 towers stand about 9 mm proud of the plate.
8. **Arm and servo:** the arm base bolts on with 4 M5 (no C-clamps; the holes as in the plate drawing of the A manual page 3.1: lugs at x = 17.2 and 119.2). The STS3215 in its cradle on top, shaft down through a 10 mm hole to the printed pulley below the platform; 2 idler bearings on the underside, one each side of the pulley (S-bend as in A page 5.4, wrap about 150 degrees); belt clamps on the end stops, belt level about 25 mm above the table, between the rails (the trucks' inner faces are 7 mm from the centre line: keep the belt centred).
9. **End stops** on the tubes at each end (about 30 mm from the tube ends), bumpers in the slots. Travel between the stops about 2.4 m.
10. **Cables:** the servo bus cable and the 12 V pair for the platform (and the 5 V buck for the Pi) hang in a **loose loop of 100 mm radius or more** from a bungee on a post at the deck centre; no drag chain needed. Standard cables flexed 4.5e4 times at 15 x their diameter should survive (an ESTIMATE): inspect every 100 games and keep a spare ($6). A generic plastic drag chain (10 x 15, R28, $10 to 15 per m) only works with cables 3.7 mm thick or less, so the loop is the default.
11. **First power-on, homing, tests:** set servo ID 7 alone on the bus, run `src/robot/carriage_driver.py` (mm_per_turn 120, home by stall at the end stop at 15 mm/s, stroke_mm about 2,350), A manual pages 7.1 to 7.3 apply. The servo is on the arm's own supply: see A page 6.5 for the current numbers (about +0.25 A moving, +1.7 A at the torque limit).
12. **Vision system** (separate, $146): the camera mast bolts to the rear of the platform; geometry, clearances and camera placement are in `SIMUL_RAIL_OPTION_C.md` (pairs at y = +-75 and x = -365 and -215 behind the arm: keep that).

## Numbers (estimates, `option_d_model.py`)

- One truck, vertical: 0.53 N/um (series: bearing 17, race-on-tube contact 17.5, tube wall 0.7, tube between saddles 4.2, printed truck 15 N/um): the thin tube wall (EMT 1.07 mm) dominates; rigid or IMC conduit gives 2.2 N/um.
- Roll about the beam, trucks alone: K = 4 x 0.53 N/um x (0.041 m)^2 = 3,590 N.m/rad. The plywood twists too: torsion of a 150 x 18.3 mm plank (G = 0.6 GPa ASSUMED) over the 40 mm from the arm base lugs to each truck pair gives 9,200; in series **2,580 N.m/rad** (3 N.m: 1.2 mrad, 0.6 mm at 0.5 m). With IMC: 14,700 and 9,200 give 5,650. Trucks at x = +-150 instead of +-75 would drop the total to 2,070: keep them under the base lugs.
- Pitch of the platform (4 trucks at +-75 mm along x): about 12,000 N.m/rad.
- Pitch of one truck (rows 36 mm apart): about 170 N.m/rad (the bench number: 10 N.m tilts it 58 mrad); two trucks 150 mm apart on a rail: about 12,000 (consistent).
- Rolling friction about 2 N (24 bearings at 20 N preload x 0.004): the servo's 51 N continuous is far more than enough. Belt stretch and holding: as in `SIMUL_RAIL_OPTION_C.md` (0.1 to 0.3 mm per 10 N, no lock).
- Contact: a 608 on the tube reaches 1.6 x yield (400 MPa) at 0.8 N; at the 20 N preload the first pass makes a groove (plastic run-in), then the contact becomes a line and stops growing: bench test 5. Hard stops and parking spots will mark first.
- Height: tube axis 30 mm (tube bottom 18.3, top 41.7); truck 28 mm below the axis (2 mm clear of the table; the bolt heads stop 4 mm clear) and a flange 12 mm above it (42); plywood 18.3 + shim 1.7 (1 to 2.5) = platform top 62.0, underside 43.7, 2.0 over the tube top. Fit check (`parts_check_d.json`): M8 head inner edge 7.2 mm from the centre line (saddle web 6.5: 0.7 mm clear), nut and thread outer edge 33.5 (limit 34).

## Risks and open items (what is NOT known)

1. **The plank clears the tube by only about 2 mm** (and the truck clears the table by 2 mm): the tube must be straight within 1 mm and the table flat under the trucks. Fix if it rubs: route a 3 mm groove in the plywood underside along each tube, or take 1 mm off the shim.
2. **Tube dent and wear** of 4.5e4 passes; zinc coating wears off, rust on the track: wax it. Bench test 5; fall back to IMC. **Roll stiffness 2,600 is an estimate** (truck 0.53 N/um from textbook formulas, plywood G assumed): measure it on the built platform (10 N.m about the beam line) before relying on it.
3. **PLA creep** in the truck walls: PETG, or bearing preload by the M3 screws after 24 h (bench test 5).
4. **The truck is a second-revision geometry,** still not printed; the bolt-head gap to the saddle is 0.7 mm, the end walls 2 mm, and the tube is only bonded to the saddles (a 30 N pull at a saddle is bench test 5): windows, axle slots and screw holes are estimates; the bench test is its first test. Preload screws and slots may need a second iteration.
5. **No retail listing could be read** (Amazon 503, Home Depot 403, search blocked); sizes and prices are from memory and earlier listings. Conduit wall (1.07 mm) and OD (23.4 mm) are nominal: measure.
6. **Servo mount and horn pattern** are placeholders until measured (#400); the structural agent should check the truck walls and the cradle after that.
7. **Holding at power-off** is unmeasured (the servo's gearbox friction): measure at the robot.

## Appendix: the other options

- **Option A** (V-wheels on two 2040 aluminium beams, 18 wheels): about $400 mechanism, bench-test gated; manual in `SIMUL_RAIL_BUILD.md`.
- **Option C** (608 bearings on 3/16 in steel angle with hold-down rollers): about $343 mechanism, stiffer, more parts; sizing and the camera mast in `SIMUL_RAIL_OPTION_C.md`.
