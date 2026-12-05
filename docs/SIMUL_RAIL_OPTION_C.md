# Simul rail option C: ball bearings on steel angle, everything on one carriage (sizing, DRAFT, nothing built or ordered)

DRAFT, ESTIMATES (Palmgren, Hertz, beam bending, pinhole optics; nothing tested). Numbers come from `hardware/simul_rail/tools/roller_roll_model.py` and `camera_mast_model.py`. Not a manual: the option A manual is not rebuilt until the user picks.

**Why C is possible:** position accuracy comes from vision (ChArUco on the table, the cameras on the platform), so the carriage only has to travel roughly and to be STABLE when parked (roll stiffness 7,500 N.m/rad, 15 N.m swing, 29 N.m stall still apply).

## Result first

| | C (this sizing) | A (V-wheels, current manual) |
|---|---|---|
| Roll stiffness K (compressed side only, target 7,500 N.m/rad) | **50,000 N.m/rad with 2 top rollers per rail on 3/16 in angle (6.7x target); 100,000 with 4** | 1,350 / 4,500 / 9,000 at k = 0.03 / 0.1 / 0.2 N/um; needs k of 0.17 N/um: conditional on a bench test |
| Per roller | about 7 N/um (3 N/um with 1/8 in angle) | 0.2 to 0.6 N/um assumed |
| Mechanism cost (no cameras) | **about $275 (power on the rails) or about $410 (chain + rated cables)** | about $400 |
| With 4 board cameras, mast, computer | **about $550 (rails power, Wi-Fi) or $685 (chain)** | about $675 + a larger chain for Ethernet |
| Deck | + $110 | + $110 |

## Mechanism

- **Rails (2, 120 mm apart, as A, so the boards stay at 75 mm):** hardware-store steel angle 1-1/2 x 1-1/2 x **3/16 in** (4.8 mm; 1/8 in is 2x softer, see the table), mounted UPSIDE DOWN on the deck: the vertical leg is screwed down through brackets, the horizontal leg is a flange overhanging toward the carriage (the "lip"). Length 2.62 m: a 10 ft piece or two 8 ft pieces with a splice plate (steel angle, a few mm bow over 2.4 m is fine).
- **Guide rail (+y):** 4 top rollers (608 skate bearings, 22 mm OD, on M8 axles, fork-mounted) on the flange top 14 mm from the corner; 4 side rollers (vertical axles) pinching the vertical leg and the flange edge (one spring-loaded per pair: soft in y); 4 hold-down rollers under the flange (spring-loaded arm against a hard stop, 150 N preload per roller, spring 20 N/mm so a 0.5 mm height error changes the preload by 10 N).
- **Support rail (-y):** 4 top rollers and 4 hold-down rollers, NO side rollers, and the axles sit in slots across the carriage (float in y +-3 mm): it cannot bind on straightness. Hold-down is needed on BOTH rails because the arm rolls the carriage both ways (a free support rail would lift at about 2 N.m, the weight moment).
- **Carriage:** 3/4 in plywood plate 300 x 140 with steel angle brackets for the 24 bearings, plus the same arm base holes (#61) and STS3215 drive as A.

## Stiffness (per roller: bearing, rail contact, axle, bracket, rail flange in series)

| item | N/um | basis |
|---|---|---|
| 608 radial at 110 N, no clearance | 24 | Palmgren, 7 balls of 3.97 mm |
| outer race on the steel flange | 550 | Hertz line contact |
| M8 axle, fork-mounted | 147 | 48 E I / L^3, L 24 mm |
| bracket / plywood | 40 | assumed |
| flange of the angle as a cantilever, roller 14 mm from the corner | 4.4 (1/8 in), **14.8 (3/16 in)**, 34 (1/4 in) | 3 E I / a^3, width 7 mm |
| **per roller, series** | **3.3 / 7.0 / 9.5** | |

K = n x k x L^2, L = 60 mm: 3/16 in angle, 2 rollers per rail: **50,000 N.m/rad**; 3 per rail: 75,000. Margins: 6.7x to 10x the target (A: 1.2x at k = 0.2, unproven). The flange is the weak link, so use 3/16 or 1/4 in angle. **Play, not stiffness, is the risk:** the hold-down springs take up clearance; with 0.05 mm of leftover clearance the tip moves 0.2 mm free (0.1 mm: 0.4 mm). Vision corrects both.
- **Lift-off:** the tension rail needs 106 N (15 N.m swing) or 223 N (29 N.m stall) of rigid hold-down: 2 rollers per rail at 150 N preload = 300 N: OK to the stall. Rolling friction about 3 N (A: about 7 N).
- **Wear and brinelling (1e5 cycles, parked at a station for days):** static contact stress 200 / 270 / 330 MPa at 60 / 110 / 160 N per roller on steel (A36 yield 250 MPa, onset of yield about 1.6x = 400 MPa): no permanent dent at 110 N, marginal at 160. Aluminium angle: 190 MPa at 110 N but it gums and galls under rolling steel races (no data here): use steel. Hot-rolled angle has mill scale: wire-brush the track, wax it. Estimates only: do a 1e4-pass scribe test on a scrap.

## Drive and holding

Same STS3215 + 60T pulley + belt (A's pages 5.x). Holding under the arm's reaction: belt stretch (EA 25 kN assumed, 2.6 m) at the carriage = 94 N/mm near an end, 38 N/mm at mid-stroke: a 10 N reaction moves it 0.11 to 0.26 mm (plus 0.17 to 0.33 mm gearbox backlash): vision corrects it. Servo holding torque 0.19 N.m = 6 percent of stall: no lock needed while powered. **Unknown: holding when the servo is unpowered** (gearbox friction not specified): measure at the robot (#400). Rolling bearings add no holding friction (A's wheels did).

## Camera mast (one mast, 4 board cameras = 2 stereo pairs, one pair per board row; the wrist camera stays on the gripper)

- **Geometry:** board 57 mm squares, 456 mm + 15 mm border each side, near edge 75 mm from the beam line, far edge 561 mm; the tallest piece (37 mm) on the far rank is the worst case; table markers up to 100 mm beyond. A central mast 25 x 25 x 1.5 steel tube at plate x = -190 (40 mm behind the plate's rear edge, on a bracket), camera height z = 700 above the deck, a 250 mm crossbar (20 x 20) at the top, cameras at x = -265 and -115, y = +-25 (baseline 150 mm along x, one pair looking +y and one -y), aimed at the board's middle (yaw/pitch from the aim search in the script, roughly 45 to 60 degrees down).
- **Lens and resolution (1080p):** to hold the whole board plus markers the lens needs **81 degrees along the 1920 px axis** (at z = 700; 87 degrees at z = 600, 74 at 800, 69 at 900): a 90 to 100 degree DFOV USB module. **Far rank: 1.4 px/mm = 0.71 mm/px, a 57 mm square = 81 px;** depth step at 0.3 px disparity 1.1 mm (baseline 150 mm), disparity 300 px.
- **Occlusion by the arm:** in the folded park pose (along the beam, 140 mm wide, up to 262 or 350 mm) 2 of 18 test rays are blocked (the near-rank corner at the far x end, which the arm body lies over): take the stills with the arm parked; for the near corner use the other pair or move the arm. The arm's WORKING sweep occludes everything: stills only when it is parked.
- **Envelope for the #345 scene (plate coordinates, mm):** post 25 x 25 at x = -190, y = 0, z from 62 to 700; crossbar x -315 to -65, y +-10, z 700 to 720; cameras 30 x 30 x 25 at x = -265 and -115, y = +-25 to +-35, z about 700; bracket behind the plate edge, x -150 to -215, y +-40. The arm's pan range is -115 to +120 degrees about +x, so its sweeps never go behind about 120 degrees; the crossbar's front end (x = -65, 113 mm behind the pan axis) is 64 mm from the 120 degree ray in plan and 450+ mm above the arm base: for the reach agent to check against the arm's real links and the wrist camera. Home stops move 50 mm outward (the bracket overhangs the plate by 65 mm).
- **Stiffness:** tube L 0.64 m, tip 0.4 kg (4 cameras, bar, mounts): **first natural frequency 37 Hz** (24 Hz at z = 900), tip deflection **0.013 mm per 1 m/s2** of carriage acceleration (0.012 px at 1 m), decay 0.85 s at 0.5 percent damping: wait about 2 s after a move, stills only. Extra weight 14 N at x = -190: pitch moment 2.7 N.m about the plate centre; acceleration moment 0.5 N.m at 1 m/s2 (the arm swing is 15 N.m): negligible for roll. The carriage roll under the arm (15 N.m at 50,000 N.m/rad = 0.3 mrad) tilts the cameras 0.3 mrad (0.3 mm at 1 m): calibrate with the arm parked.
- **Cameras:** 4 x fixed-focus 1080p USB UVC modules with a 90 to 100 degree lens, about $25 to $35 each (OV2710 or IMX323 class; prices NOT checked). **Rolling shutter is enough: stills of a static scene, the platform and the arm parked.** Global shutter (about $60+ each, e.g. 1.6 MP mono) only if you want ChArUco localization while it moves. Fixed focus set to about 1 m; stereo calibrate per pair after mounting.
- **USB and compute:** 4 board cameras in MJPEG 1080p15 are about 80 Mbit/s plus the wrist camera: one powered USB 3 hub on a USB 3 port of a Raspberry Pi 5 (or an Intel N100 mini PC) is enough for on-demand capture; no streaming. The Pi on the carriage also runs the arm's servo bus and the rail servo (A's driver), so the cables crossing to the carriage are power, plus data if you do not use Wi-Fi.
- **Power on the carriage:** 12 V in, a 5 V 5 A buck for the Pi, hub and cameras (about 12 W, 1.1 A at 12 V), the arm and rail servo from 12 V as now. A second 12 V 5 A supply (about $15) for the rail servo + electronics (1.3 A typical, 2.8 A at the rail's torque limit); the arm keeps its 12 V 5 A (63 to 69 percent).

## Cables (cheapest robust; all of them cross to a carriage that moves about 4.5e4 times)

| option | crosses | cost | verdict |
|---|---|---|---|
| **R1: power on the steel rails** (guide = +12 V, support = GND, spring brass brush pickups, 12 V is not a shock hazard; fuse the supply) + Wi-Fi 5 GHz Pi to host | nothing flexes | about $20 | cheapest, no flex life; contact resistance on the rails and wireless jitter are the risks: the arm bus runs on the Pi (watchdog), the host sends targets; hardware e-stop cuts the servo supply. TRY FIRST. |
| R2: chain + rated cables, power only | 2 x 0.5 mm2 drag-rated pair (OD 3.5 mm) in the R28 igus chain of A | about $120 | fits R28; 0.5 mm2 drops 0.8 V over 4 m at 2.8 A: use 24 V with a 24 to 12 V and 5 V buck on the carriage |
| R3: chain + Ethernet + power | CAT6 drag-rated (OD 6 mm: dynamic radius 45 mm) + the pair | about $155 + a larger chain | needs R48: a 15 x 30 chain, 24 mm tall under the plate and about 120 mm tall ahead of it: no |
| (A as built: chain + 3 rated cables, no computer on the carriage) | bus, USB, 12 V | about $120 | can't carry 4 more cameras |

## Cost (C, ESTIMATES in USD, none checked)

| item | $ |
|---|---|
| steel angle 3/16 in x 2 (10 ft or 2 x 8 ft each) + splice plate, brackets and #10 screws | 70 |
| 608 skate bearings, 24 (2 packs of 20) | 18 |
| M8 axles, nuts, washers, spacers, slotted blocks | 20 |
| springs for 8 hold-downs (20 N/mm, 150 N) | 12 |
| plywood 3/4 in plate + steel brackets | 45 |
| STS3215 + 60T pulley + 2 idlers + belt + clamps + anchor bars + hard stops (as A) | 63 |
| rail shims, wax, misc | 25 |
| 12 V 5 A supply + 12 V 3 A (arm keeps its own) | 15 |
| power pickups (R1) | 20 |
| **C mechanism (rails power)** | **about 275** (chain + rated cables R2: about 375) |
| 4 stereo cameras at about 30 | 120 |
| mast (tube, crossbar, mounts, bracket) | 40 |
| Raspberry Pi 5 4 GB, SD, cooler, 5 V buck 5 A, powered USB hub | 116 |
| **C total with cameras and computer (R1)** | **about 550** |
| A total with the same cameras and computer | about 675 |

## Alternatives checked for "stable when parked, roughly positioned" (cheaper than C?)

| idea | about | verdict |
|---|---|---|
| **C-prime: steel V-groove sliding-gate wheels (4 in) on the angle edge** instead of 608s | $100 for 8 | fewer parts, bronze-bushed bores have 0.2 to 0.5 mm play and unknown stiffness; test one wheel pair on a scrap angle first |
| barn-door flat-track kit (steel flat bar + hanger wheels), 6.6 ft | $50 to 60 per kit, 2 needed | wheels are on top of a flat bar with an anti-jump block only: no hold-down, loose |
| ball-bearing drawer slides | $15 per pair | the stroke is 0.6 m, not 2.3 m; stacking slides adds play; no |
| strut channel (Unistrut) as the guide | $35 per 10 ft | the in-turned lip is the hold-down; C's inverted angle is simpler to roll on |

## Open / not decided

Hold-down arm design and spring preload (150 N) need a bench check; angle straightness and flange flatness; contact wear (scribe test); the park pose of the arm for the stereo view; mast envelope vs the arm's real sweeps (reach agent, #345); camera models and prices; Wi-Fi jitter for the arm bus; servo holding at power-off. The user picks A or C before any manual is rebuilt.
