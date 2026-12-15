> **Superseded for the build by docs/SIMUL_BUILD_GUIDE.md (#591, tracked in #593); this doc is history.**

# Simul rail option C: ball bearings on steel angle, everything on one carriage (sizing, DRAFT, nothing built or ordered)

DRAFT, ESTIMATES (Palmgren, Hertz, beam bending, pinhole optics; nothing tested). Numbers come from `hardware/simul_rail/tools/roller_roll_model.py` and `camera_mast_model.py`. Not a manual: the option A manual is not rebuilt until the user picks.

**Why C is possible:** position accuracy comes from vision (ChArUco on the table, the cameras on the platform), so the carriage only has to travel roughly and to be STABLE when parked (roll stiffness 7,500 N.m/rad, 15 N.m swing, 29 N.m stall still apply).

## Result first

| | C (this sizing) | A (V-wheels, current manual) |
|---|---|---|
| Roll stiffness K (compressed side only, target 7,500 N.m/rad) | **50,000 N.m/rad with 2 top rollers per rail on 3/16 in angle (6.7x target); 100,000 with 4** | 1,350 / 4,500 / 9,000 at k = 0.03 / 0.1 / 0.2 N/um; needs k of 0.17 N/um: conditional on a bench test |
| Per roller | about 7 N/um (3 N/um with 1/8 in angle) | 0.2 to 0.6 N/um assumed |
| Mechanism cost incl. power and cable (no cameras) | **$343 (flex-rated 24 V pair in a cheap chain, recommended) or $313 (brush pickups on the rails, cheapest, risky)** | $400 |
| With 2 new cameras (you own 2 + the Pi), mast, Pi accessories | **$489 (flex pair in a chain) or $459 (brushes)** | $546 + a larger chain for Ethernet |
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

- **Geometry (revised 2026-12-04 after the reach agent's view check):** board 57 mm squares, 456 mm + 15 mm border each side, near edge 75 mm from the beam line, far edge 561 mm; the tallest piece (37 mm) on the far rank is the worst case; table markers up to 100 mm beyond. Mast: 25 x 25 x 1.5 steel tube at plate x = -190 (40 mm behind the plate's rear edge, on a bracket), camera height z = 700 above the deck; at the top a cross arm along y (x -200 to -180, y -85 to +85) and, at each end, a camera bar along x at **y = +-75** (outside the arm's 140 mm park band): the +y pair at x = -365 and -215 (baseline 150 along x, both behind the post), looking +y, the -y pair mirrored; aimed at the board's middle.
- **Lens and resolution (1080p):** to hold the whole board plus markers the lens needs **81 degrees along the 1920 px axis** (at z = 700; 87 degrees at z = 600, 74 at 800, 69 at 900): a 90 to 100 degree DFOV USB module. **Far rank: 1.4 px/mm = 0.71 mm/px, a 57 mm square = 81 px;** depth step at 0.3 px disparity 1.1 mm (baseline 150 mm), disparity 300 px.
- **Occlusion by the arm, view check (18 rays per camera: corners, middles and edge midpoints of the board at board top and at piece-top height, the arm folded forward in its park pose, 140 mm wide, top 262 or 350 mm):** the first placement (cameras on the beam line, y = +-25, baseline along x, x -265/-115) loses the near corner and near border: **2 of 18 rays blocked in camera 1 and 4 in camera 2** (the reach agent counted 1 to 2 per camera). Cameras OFF the arm's band do not: **y = +-60: 1 blocked (top 262), 2 (top 350); y = +-75: 0 blocked in both cameras at both arm heights; y = +-100 and +-125: 0.** A higher mast does NOT help (z 900 at y = 25: still 2 and 4); a vertical baseline at y = 25 still blocks 2 and 2. So **put each pair out at y = +-75 or more, toward its own board row, on short arms off the crossbar** (the table of the scan is in `camera_mast_model.py placement_scan()`). With the pair shifted back (x -365/-215, y = +-75, z 700): lens 75 degrees along the 1920 px axis, **far rank 1.57 px/mm (above the 1.2 asked)**, depth step 1.0 mm, 0 blocked of 18 in both cameras at both arm heights; at x -265/-115: 80 degrees, 1.54 px/mm, 0 blocked. The wrist camera still covers the near corner when the arm is not parked (the arm's WORKING sweep occludes everything: stills with the arm parked).
- **Envelope for the #345 scene (plate coordinates, mm) with the pairs at y = +-75:** post 25 x 25 at x = -190, y = 0, z from 62 to 700 (unchanged: the reach agent's sweeps found it 27 mm from the upper arm, the wrist-housing loop 15 mm and the bracket 12.7 mm, no contact over 22 squares); cross arm x -200 to -180, y -85 to +85, z 700 to 720; camera bars 20 x 20, x -365 to -200, y +75 and -75, z 700 to 720; cameras 30 x 30 x 25 at x -365 and -215, y +-75, z about 700; mast bracket as before (x -215 to -150, y +-40). The cameras are 25 mm further back than the post at their nearest (x -215 vs the post's x -190), 75 mm out in y and 640+ mm above the folded arm: **clearance to the arm must still be re-run by the reach agent with these boxes (needs 25 mm or more)**; the plan estimate is at least 50 mm behind the arm's rearmost reach at x = -150 (27 mm to the post at x = -177) before the y offset. The ends of the camera bars, 215 mm behind the plate's rear edge, overhang the home stop: stops move 50 mm outward as before.
- **No C-clamps on the carriage:** the arm base BOLTS to the plate with 4 M5 bolts (through holes in the plate with nuts below, or your M5 flanged inserts screwed into the 3/4 in plywood, pilot sizes per the manual's page 0.6 test on scrap; #61, the base lugs at plate x = 17.2 and 119.2). The C-clamps of the table tests are not used here, so nothing sits where the mast and cameras go.
- **Mast bracket vs the base (plan figure below, plate coordinates):** the bracket (x -215 to -150, y +-40) is behind the plate's rear edge (x = -150), bolted to the plate rear with 2 M5 at (x = -144, y = +-50), 17 mm from the nearest wheel bolt and 26 mm from the servo cradle's corner (cradle x -140 to -80, y -24 to 14). Nearest base bolt (17.2, -40): **167 mm from the bracket**; the base footprint (assumed 145 x 110, x -5 to 140): **145 mm clear**. The post (x -190) is 207 mm behind the nearest bolt. Nothing of the mast is in the arm's sweep (the pan range ends at 120 degrees; the dead zone behind it holds the mast, crossbar, cameras and the Pi box).
- **Your Pi:** default in a vented box (about 100 x 70 x 35, printed or plywood) on the mast bracket, x -212 to -156, y +-28, with the powered hub and the 5 V buck: behind the plate, away from the arm and its heat. Alternative: a 85 x 56 x 15 mm pocket in the plywood top between the servo cradle and the arm base (x -75 to -9, y -45 to 45), hub and buck in a box above it (the plywood is 19 mm thick: a pocket leaves 4 mm: only for the bare board).

![plan view](simul_rail_option_c_plan.png)

- **Stiffness:** tube L 0.64 m, tip 0.4 kg (4 cameras, bar, mounts): **first natural frequency 37 Hz** (24 Hz at z = 900), tip deflection **0.013 mm per 1 m/s2** of carriage acceleration (0.012 px at 1 m), decay 0.85 s at 0.5 percent damping: wait about 2 s after a move, stills only. Extra weight 14 N at x = -190: pitch moment 2.7 N.m about the plate centre; acceleration moment 0.5 N.m at 1 m/s2 (the arm swing is 15 N.m): negligible for roll. The carriage roll under the arm (15 N.m at 50,000 N.m/rad = 0.3 mrad) tilts the cameras 0.3 mrad (0.3 mm at 1 m): calibrate with the arm parked.
- **Existing cameras (you own 1 overhead + 1 side):** buy ONE MORE OF EACH EXISTING MODEL so each stereo pair is matched (same lens and sensor; mixed pairs still calibrate but matched is better): one pair per board row. **Their lens must give about 81 degrees along the 1920 px axis at a mast height of 700 mm (87 at 600, 74 at 800, 69 at 900):** a narrower existing lens means a taller mast (the 0.84 m tube is still 24 Hz); a lens wider than that just lowers the px/mm. Note the model and FOV of both (#400 section H).
- **Cameras:** 4 x fixed-focus 1080p USB UVC modules with a 90 to 100 degree lens, about $25 to $35 each (OV2710 or IMX323 class; prices NOT checked). **Rolling shutter is enough: stills of a static scene, the platform and the arm parked.** Global shutter (about $60+ each, e.g. 1.6 MP mono) only if you want ChArUco localization while it moves. Fixed focus set to about 1 m; stereo calibrate per pair after mounting.
- **USB and compute:** 4 board cameras in MJPEG 1080p15 are about 80 Mbit/s plus the wrist camera: one powered USB 3 hub on a USB 3 port of the Raspberry Pi you already own is enough for on-demand capture if it is a **Pi 4 or Pi 5 (USB 3)**; a **Pi 3 (USB 2.0 only, shared with its Ethernet) would be tight for 5 cameras**: capture two at a time. No streaming. The Pi on the carriage also runs the arm's servo bus and the rail servo (A's driver), so only power crosses (24 V); data goes over Wi-Fi and is non-real-time (stills, commands, telemetry).
- **Power on the carriage:** one 24 V feed crosses (see Cables), a 24 to 12 V 10 A buck feeds the arm's bus board and servo 7 (arm 3.1 to 3.4 A typical, 5.5 A peak, rail servo 0.2 to 1.7 A), a 24 to 5 V 5 A buck feeds the Pi, hub and cameras (about 12 W, 0.5 A at 24 V). Total worst case about 8.3 A at 12 V = 4.6 A at 24 V.

## Cables and power (everything crosses to a carriage that moves about 4.5e4 times)

With the computer on the carriage the arm's servo bus, the rail servo and the cameras are all LOCAL (USB / serial on the carriage): **Wi-Fi only carries non-real-time traffic** (capture commands, stills of about 1 MB, trajectories and telemetry); a dropout makes the Pi hold or stop the arm (watchdog) and cannot disturb a servo loop. The e-stop is hardwired: a relay in the power feed plus a button at the rail.

**What must cross: power for everything.** Arm 3.1 to 3.4 A typical (5.5 A peak) + rail servo and electronics 1.3 to 2.8 A at 12 V = up to 8.3 A at 12 V. At 12 V that does not fit a thin cable (0.5 mm2: 2.5 V of drop over 4 m); **feed 24 V** (4.6 A at the worst case) and step down ON the carriage: 24 to 12 V 10 A buck for the arm bus board and servo 7, 24 to 5 V 5 A for the Pi, hub and cameras. A 2 x 0.5 mm2 drag-rated pair (OD about 3.5 mm, dynamic radius 7.5 x OD = 26 mm: fits R28) drops 1.4 V of 24 V (6 percent) at 4.6 A: fine for the buck input. The 12 V 5 A arm supply and the 12 V 3 A rail supply of the A manual are replaced by one 24 V 10 A supply (about $25).

| option | crosses | extra cost | verdict |
|---|---|---|---|
| **R2b (recommended): 2 x 0.5 mm2 flex-rated 24 V pair (about $20 for 4 m: Lapp OLFLEX FD / igus chainflex class, NOT checked) in a cheap generic 10 x 15 R28 printer chain (about $10 to 15 per m, 2.4 m: about $30, outer size NOT checked) + Wi-Fi 5 GHz for data** | one flexing pair, rated for 1 million cycles | about $50 (cable + chain) | no sliding contact: no rust, no brush wear, no dropout from contact resistance; the generic chain's cycle life is unknown: spare chain and a re-inspection every 100 games; the igus 09.10.028.0 (about $90) is the safe upgrade |
| **R1 (cheapest, risky): 24 V on the steel rails** (guide +, support GND, spring brass or copper-graphite brushes, fuse; 24 V is below the shock limit) + Wi-Fi | nothing flexes | about $20 | RISKS: steel angle rusts and mill scale insulates (needs a bright, waxed or copper-taped contact strip); contact resistance 10 to 100 mohm varies (0.05 to 0.5 V at 4.6 A), dips reset the Pi and brown out servos unless the carriage has a bulk capacitor or ride-through UPS; brush wear over 230 km of rubbing in 40 days; every rail splice and bearing hop can break contact; the two rails are 120 mm apart under the arm (a dropped tool shorts them: fuse). Try only as a bench experiment first. |
| R3: chain + Ethernet + power | CAT6 drag-rated (OD 6 mm: dynamic radius 45 mm) + the pair | about $105 + a larger chain | needs R48: a 15 x 30 chain, about 24 mm tall under the plate and about 120 mm tall ahead of it: no, Wi-Fi is enough |

## Cost (C, ESTIMATES in USD, none checked; the Pi board is NOT counted: you own it)

| item | $ |
|---|---|
| steel angle 3/16 in x 2 (10 ft or 2 x 8 ft each) + splice plate, brackets and #10 screws | 70 |
| 608 skate bearings, 24 (2 packs of 20) | 18 |
| M8 axles, nuts, washers, spacers, slotted blocks | 20 |
| springs for 8 hold-downs (20 N/mm, 150 N) | 12 |
| plywood 3/4 in plate + steel brackets | 45 |
| STS3215 + 60T pulley + 2 idlers + belt + clamps + anchor bars + hard stops (as A) | 63 |
| rail shims, wax, misc | 25 |
| 24 V 10 A supply (replaces the 12 V 5 A arm supply and the 12 V 3 A rail supply) + 24 to 12 V 10 A buck | 40 |
| R2b: flex-rated 24 V pair + generic chain | 50 |
| **C mechanism incl. power and cable (R2b)** = 70+18+20+12+45+63+25+40+50 | **343** |
| (R1 brush pickups instead of R2b: 20, mechanism 313) | |
| 2 NEW cameras at about 30 (you already own 1 overhead and 1 side camera) | 60 |
| mast (tube, crossbar, mounts, bracket) | 40 |
| Pi accessories: SD card 10, cooler 12, 5 V 5 A buck 9, powered USB 3 hub 15 | 46 |
| **C total with cameras, mast, Pi accessories (R2b)** = 343+60+40+46 | **489** (R1: 459) |
| A total with the same cameras, mast, Pi accessories = 400+60+40+46 (A's $400 is its mechanism with the igus chain) | 546 |

## Alternatives checked for "stable when parked, roughly positioned" (cheaper than C?)

| idea | about | verdict |
|---|---|---|
| **C-prime: steel V-groove sliding-gate wheels (3 to 4 in, 1/2 in bore) on the flange edge** instead of the top and side 608s (V-groove gives the guidance: 2 wheels per rail instead of 4 top + 2 side; hold-down as C) | 4 wheels at $12 bushed or $20 ball-bearing = $48 to 80 (C's 16 top/side 608s + axles: about $35) | **stiffness per wheel about 6 N/um bushed (series: bushing 10, V contact 100, 1/2 in axle 30, bracket 40) and 9 with ball bearings: K = 2 wheels x 6 x L^2 = 43,000 N.m/rad, about the same as C** (estimate). **Play is the problem:** a bushing runs 0.2 to 0.5 mm of radial clearance = 0.8 to 2 mm of free tip motion (c / 2 L x 0.5 m): over the 1 mm budget; ball-bearing gate wheels 0.05 mm = 0.2 mm. Costs $15 to $45 MORE than C: not worth it unless ball-bearing wheels measure tight; test one pair on a scrap angle |
| barn-door flat-track kit (steel flat bar + hanger wheels), 6.6 ft | $50 to 60 per kit, 2 needed | wheels are on top of a flat bar with an anti-jump block only: no hold-down, loose |
| ball-bearing drawer slides | $15 per pair | the stroke is 0.6 m, not 2.3 m; stacking slides adds play; no |
| strut channel (Unistrut) as the guide | $35 per 10 ft | the in-turned lip is the hold-down; C's inverted angle is simpler to roll on |

## Open / not decided

Hold-down arm design and spring preload (150 N) need a bench check; angle straightness and flange flatness; contact wear (scribe test); the park pose of the arm for the stereo view; mast envelope vs the arm's real sweeps (reach agent, #345); camera models and prices; Wi-Fi jitter for the arm bus; servo holding at power-off. The user picks A or C before any manual is rebuilt.
