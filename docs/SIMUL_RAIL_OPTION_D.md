# Simul rail, option D: wheels on conduit (the MPCNC pattern). Build manual, DRAFT

DRAFT: not built, not tested, nothing ordered. Every price and size is an ESTIMATE. The numbers come from `hardware/simul_rail/manual/option_d_model.py` (estimates from textbook formulas, not measurements). Decided by the user, 2026-12-05: the table mechanism must cost $50 to $100 and be simple: wheels, a wooden platform, stability.

**What it is:** two steel conduit tubes (3/4 in EMT, 10 ft) lie on the table, held 2 cm up by printed clips. Four printed trucks, each holding six 608 skate bearings that wrap the tube, carry a plywood platform. The arm bolts to the platform. A second STS3215 servo (the arm's own bus) pulls the platform with a belt. Positions come from vision (the cameras on the platform and the ChArUco markers on the table, plus the wrist camera), so the mechanism only has to move roughly and sit still. This is the pattern of V1 Engineering's Mostly Printed CNC (MPCNC); I could not fetch its pages from here, so I did not check its numbers.

![layout](simul_rail_option_d.png)

## Result first

| | Option D |
|---|---|
| **Mechanism cost** | **about $100** ($106 with filament, $91 if you already own the PLA; the servo is $25 of it). Estimates, +-15 percent. |
| **Vision system (listed separately)** | **about $146:** 2 new cameras $60, mast $40, Pi accessories $46 (see `SIMUL_RAIL_OPTION_C.md`) |
| **Roll stiffness** (4 trucks, rails at +-60 mm) | **about 7,600 N.m/rad** (the user's sim: a normal move twists the carriage about 3 N.m, and the targets of 3,000 are met 2.5 times). At 3 N.m the twist is 0.2 mm at 0.5 m; at the 15 N.m swing 1.0 mm; at the 29 N.m stall 1.9 mm. Compressed side only: 3,800. A thicker tube (see risks) makes it 4 times stiffer. |
| **Near edge of the boards** | the truck is 38 mm wide on each side of the tube: **at least 100 mm from the beam line, +25 mm against A and C (75 mm). The reach agent must check this.** |
| **Arm base height** | **platform top about 91 mm above the table (A and C: 62 mm): +29 mm. The reach agent must check this too.** |
| **Tube dent** | a 608 race on a thin conduit wall dents it at about 1 N per bearing (Hertz): a faint groove will form on the first passes. The bench test measures how deep it gets. |

## Bench test first ($8 to $15)

You need: 1 m of the conduit (cut it from a 10 ft piece you will use anyway), 2 printed clips, **1 printed truck** with 6 bearings and M8 bolts, a plywood scrap about 300 x 150 mm, a dial indicator, a luggage scale or a 2 kg weight, a 0.5 m stick or the plywood as a lever. Put the tube on 2 clips 600 mm apart, screwed to a workbench or the deck. Bolt the plywood on top of the truck with 4 M5 bolts.

| test | how | expected | go |
|---|---|---|---|
| 1. Rolling | pull the truck with the scale along 1 m | 2 to 5 N to keep it moving, smooth | under 8 N, no catch at the clips |
| 2. Rattle | 2 N up and down at the end of a 0.5 m lever, dial at the tip | play under 0.3 mm | under 0.3 mm (set the preload screws, firm finger push) |
| 3. Vertical stiffness | 20 N (2 kg) straight down on the truck, dial on the plywood | 14 to 40 um (0.5 to 1.4 N/um) | at least 0.25 N/um = under 80 um at 20 N |
| 4. Tip, 10 N.m | 20 N at 0.5 m on the lever along the tube, dial at the tip, then compute the angle | about 58 mrad (3.3 degrees) for ONE truck; two trucks 300 mm apart are about 70 times stiffer | under 100 mrad |
| 5. Dent and creep | roll 20 passes over the same spot, park it 24 h with the preload on, then re-test 1 and 3 and run a fingernail or a straightedge across the track | a shiny track 1 to 2 mm wide that stops growing; push and k within 15 percent | no groove you can feel at the end, preload within 15 percent |

If 3 or 5 fail: use 3/4 in rigid or IMC conduit (OD 26.7, wall about 2.3: the script gives 2.2 N/um per truck, 4 times stiffer and a harder track); the truck file takes `TUBE_OD`.

## Parts (estimates; no listing could be read from here, so the links are store searches, not product pages)

| item | qty | est. USD | where / what to search |
|---|---|---|---|
| EMT conduit 3/4 in x 10 ft (steel, galvanised) | 2 | 14 | Home Depot or Lowe's: "3/4 in. x 10 ft. EMT conduit" (about $6 to 9 each). Measure the OD (23.4 mm nominal). |
| 608 skate bearings, 608-2RS | 26 (24 trucks + 2 idlers) | 12 | Amazon: "608 skateboard bearings 20 pack" (two packs) |
| M8 x 30 bolts + nylon-lock nuts (or M8 threaded rod 1 m + 26 nuts) | 26 | 7 | hardware store |
| M3, M4, M5 screw assortment (stainless), washers | 1 kit | 10 | M5 x 16 for the clips (36 inserts: the kit has 30 M5 and 35 M6), M5 x 40 for the platform, M3 x 8 grub screws (16) for the preload, M3 x 10 for the pulley |
| 3/4 in plywood about 450 x 260 mm | 1 | 5 | an offcut |
| STS3215 12 V servo (the arm's model, ID 7 on its bus) | 1 | 25 | same listing as the arm's servos (about $25) |
| GT2 6 mm belt, 3 m | 1 | 10 | Amazon: "GT2 timing belt 6mm 3m" |
| rubber bumpers, bungee cord, 3-pin servo cable 3 m | 1 set | 8 | hardware store / Amazon |
| PLA filament, about 750 g (trucks about 100 g each, clips about 17 g a pair) | 1 | 15 | skip if you own it |
| **Mechanism total** | | **106** | $91 without the PLA |

## Print files (`hardware/simul_rail/stl_d/`, X1C bed: all fit; PLA, 5 perimeters, 40 percent infill, trucks 60 percent: PETG if you have it, PLA creeps)

| file | qty | size (mm) | note |
|---|---|---|---|
| truck.stl | 4 | 62 x 76 x 68 | bore 27.6 for the tube; 2 rows of 3 bearing windows at 120 degrees, rows 36 mm apart; M8 axles on the tangent; the top bearing of each row sits in a slot with 2 M3 preload screws; 4 M5 platform holes at y = +-34 |
| tube_clip_base.stl + tube_clip_cap.stl | 16 + 16 | 30 x 50 x 28 | holds the tube 20 mm above the table (axis 32 mm); 2 M5 holes into the table inserts, 2 M4 cap screws |
| end_stop.stl | 2 | 30 x 50 x 34 | clamps on the tube at each end, 8 mm slot for a rubber bumper: homing stops here |
| pulley60_hub.stl | 1 | 42 x 42 x 12 | GT2-like 60 tooth pulley (pitch 2 mm, 120 mm of belt per turn), bolts to the servo horn with 4 x M3 (PLACEHOLDER pattern: measure the horn). **Printed teeth are untested: print a 10 tooth strip and try the belt first.** |
| servo_cradle.stl | 1 | 60 x 38 x 21 | already in `hardware/simul_rail/stl` (option A); the pocket and holes are PLACEHOLDERS until the servo is measured (#400) |

## Build steps

1. **Bench test** (above). Do not buy the rest before 1 to 5 pass.
2. **Print** 4 trucks, 16 clips (base + cap), 2 end stops, the pulley, the cradle.
3. **Mark the table** (the deck of 2x4s, or any flat table): two lines 120 mm apart (rails at y = +-60), 3 m long. Screw a clip every 400 mm (8 per rail): M5 x 16 into your M5 inserts, 2 per clip; mark and pre-drill the inserts as in the A manual page 1.5 to 1.6 (test pilot sizes on scrap first).
4. **Assemble the 4 trucks:** 6 bearings each on M8 axles (the nut snug, the bearing must spin freely), the 3 bearings of a row at 120 degrees; leave the M3 preload screws loose.
5. **Lay the tubes:** slide 2 trucks onto each tube from the end (they cannot be removed once the tube is clipped), then press the tube into the clips and fit the caps (M4). Check with a straightedge: the tubes should be within 2 mm of straight over 3 m; they do not have to be parallel (step 7).
6. **Preload:** push each top bearing down with its 2 M3 screws until the truck needs a firm finger push to slide (20 to 30 N), no rattle.
7. **Platform:** 3/4 plywood 450 x 260. Bolt the 2 trucks of the GUIDE rail (+y) to it with 4 M5 each (round holes). Bolt the 2 trucks of the SUPPORT rail (-y) through SLOTTED holes (5.5 x 12 mm along y) so that tubes that are not exactly parallel cannot bind. Truck spacing 300 mm. The platform underside ends up about 72 mm above the table.
8. **Arm and servo:** the arm base bolts on with 4 M5 (no C-clamps; the holes as in the plate drawing of the A manual page 3.1: lugs at x = 17.2 and 119.2). The STS3215 in its cradle on top, shaft down through a 10 mm hole to the printed pulley below the platform; 2 idler bearings on the underside, one each side of the pulley (S-bend as in A page 5.4, wrap about 150 degrees); belt clamps on the end stops, belt level about 25 mm above the table, between the rails.
9. **End stops** on the tubes at each end (about 30 mm from the tube ends), bumpers in the slots. Travel between the stops about 2.4 m.
10. **Cables:** the servo bus cable and the 12 V pair for the platform (and the 5 V buck for the Pi) hang in a **loose loop of 100 mm radius or more** from a bungee on a post at the deck centre; no drag chain needed. Standard cables flexed 4.5e4 times at 15 x their diameter should survive (an ESTIMATE): inspect every 100 games and keep a spare ($6). A generic plastic drag chain (10 x 15, R28, $10 to 15 per m) only works with cables 3.7 mm thick or less, so the loop is the default.
11. **First power-on, homing, tests:** set servo ID 7 alone on the bus, run `src/robot/carriage_driver.py` (mm_per_turn 120, home by stall at the end stop at 15 mm/s, stroke_mm about 2,350), A manual pages 7.1 to 7.3 apply. The servo is on the arm's own supply: see A page 6.5 for the current numbers (about +0.25 A moving, +1.7 A at the torque limit).
12. **Vision system** (separate, $146): the camera mast bolts to the rear of the platform; geometry, clearances and camera placement are in `SIMUL_RAIL_OPTION_C.md` (pairs at y = +-75 and x = -365 and -215 behind the arm: keep that).

## Numbers (estimates, `option_d_model.py`)

- One truck, vertical: 0.53 N/um (series: bearing 17, race-on-tube contact 17.5, tube wall 0.7, tube between clips 4.2, printed truck 15 N/um): the thin tube wall (EMT 1.07 mm) dominates; rigid or IMC conduit gives 2.2 N/um.
- Roll about the beam: K = 4 trucks x 0.53 N/um x (0.06 m)^2 = 7,600 N.m/rad.
- Pitch of one truck (rows 36 mm apart): about 170 N.m/rad (the bench number: 10 N.m tilts it 58 mrad); two trucks 300 mm apart on a rail: about 12,000.
- Rolling friction about 2 N (24 bearings at 20 N preload x 0.004): the servo's 51 N continuous is far more than enough. Belt stretch and holding: as in `SIMUL_RAIL_OPTION_C.md` (0.1 to 0.3 mm per 10 N, no lock).
- Contact: a 608 on the tube reaches 1.6 x yield (400 MPa) at 0.8 N; at the 20 N preload the first pass makes a groove (plastic run-in), then the contact becomes a line and stops growing: bench test 5. Hard stops and parking spots will mark first.
- Height: tube axis 32 mm, truck block 30 mm below and 38 mm above the axis, platform underside 72, top 91.

## Risks and open items (what is NOT known)

1. **Boards 25 mm further out (100 vs 75) and the arm base 29 mm higher (91 vs 62):** both cost reach; the reach agent has to rerun the far corners with D's numbers. Trimming the truck (3 bearings in one row, shorter block) could give back about 15 mm of near edge: not designed.
2. **Tube dent and wear** of 4.5e4 passes; zinc coating wears off, rust on the track: wax it. Bench test 5; fall back to IMC.
3. **PLA creep** in the truck walls: PETG, or bearing preload by the M3 screws after 24 h (bench test 5).
4. **The truck is a first geometry,** not printed: windows, axle slots and screw holes are estimates; the bench test is its first test. Preload screws and slots may need a second iteration.
5. **No retail listing could be read** (Amazon 503, Home Depot 403, search blocked); sizes and prices are from memory and earlier listings. Conduit wall (1.07 mm) and OD (23.4 mm) are nominal: measure.
6. **Servo mount and horn pattern** are placeholders until measured (#400); the structural agent should check the truck walls and the cradle after that.
7. **Holding at power-off** is unmeasured (the servo's gearbox friction): measure at the robot.

## Appendix: the other options

- **Option A** (V-wheels on two 2040 aluminium beams, 18 wheels): about $400 mechanism, bench-test gated; manual in `SIMUL_RAIL_BUILD.md`.
- **Option C** (608 bearings on 3/16 in steel angle with hold-down rollers): about $343 mechanism, stiffer, more parts; sizing and the camera mast in `SIMUL_RAIL_OPTION_C.md`.
