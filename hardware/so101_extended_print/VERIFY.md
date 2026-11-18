# "Double check everything will work": verification checklist

Everything here is either **checked by a script in this repo** (with the command) or marked **TO CHECK ON THE REAL ARM** (nobody has built it). Companion: the arm agent's
[`src/robot/arms/VERIFICATION.md`](../../src/robot/arms/VERIFICATION.md) (kinematics, reach, torque, FEA, spring validation in MuJoCo). If a line below disagrees with it, trust neither until the user has looked.

## A. Files and meshes (scripted, passes now)

| Check | How | Result |
| --- | --- | --- |
| Every shipped STL is watertight and consistently wound | `pytest tests/test_lengthen_link.py` (links) and the build scripts assert it for the spring parts | pass |
| Link lengths are stock +140/+150 mm | same test: 282.2 mm upper arm, 280.7 mm forearm | pass |
| Link ends (servo pockets and screw holes) are the stock geometry | `tools/validate_lengthen.py`: end zones within 0.4-0.5 mm mean of upstream | pass |
| Spring anchors are in the right place | `tools/build_spring_anchors.py` places the hook points at world (-40.8, y, 156.6) and (44.2, y, 174.6) = the arm agent's spec (110 mm behind / 40 mm above, and 58 mm out / 25 mm behind the plate) | pass |
| Anchors do not hit the arm or the shoulder | `tools/check_anchor_clearance.py <so101_ext125.xml>` (shoulder end identical to the final model)`` (below) | see section C |

## B. Bed fit (X1C 256 x 256 x 256; MK3S+ 250 x 210 x 210)

| Part (print orientation) | Size, mm | X1C | MK3S+ |
| --- | --- | --- | --- |
| Upper arm with spring ear + pin | 282 x 69 x 47 | fits diagonally (Orca arranges it; bounding box at 45 degrees about 255 mm, tight) | **does not fit** (Orca refuses) |
| Forearm | 281 x 65 x 24 | fits diagonally | fits (Orca) |
| Shoulder bracket with spring strut | 138 x 151 x 57 | fits | fits |
| Fit gauges, wrist camera mount | under 70 x 45 x 35 | fits | fits |
| A1 mini (180 mm bed), anything under 270 mm | | not possible | not possible |

Each long link is **one plate**; two do not share a bed. The plates in `slicer/` were arranged and sliced by OrcaSlicer 2.5.1, which reports an error if a part is outside the volume.

## C. Spring hook clearance and motion (script + arm agent's tendon model)

- `tools/check_anchor_clearance.py` moves shoulder_lift (-90..+90 deg) and elbow_flex (-90..+90 deg) of the arm model and measures the minimum distance of the base strut/pin to the arm and of the arm ear/pin to the shoulder parts. Its numbers are surface distances on low-poly, non-watertight meshes, so the arm agent's MuJoCo data is the reference (quoted in `README.md`); a run of this script was started but not finished, so no result file is committed.
- The arm agent measured the base hook point against the arm geometry (clearance 13.4 mm at -57 deg, 7.4 mm at -60, -2.8 mm at -65) and asked for a 12 mm base pin (done: 12 mm diamond). It also validated the **spring path** (not our printed meshes): at least 7.6 mm from every arm collision geom for shoulder_lift -60..+60 deg (worst at -60 deg, elbow -90 deg), and it asked for our meshes to be run through the same check. **Please forward `stl/springs/world/*.stl` to it.**
- Pan: the strut tip sweeps a circle of 79.6 mm radius behind the pan axis; that is why the base plate drawing shows it, and why nothing (cables, a screw) may sit behind the arm within 80 mm of the pan axis.
- **TO CHECK ON THE REAL ARM:** with the arm powered off, move shoulder_lift through its whole range by hand with the spring fitted and watch for any rub, hook rubbing on the rails, or the spring touching the cables. Software limit shoulder_lift >= -57 deg (arm agent: -60 deg leaves 7.4 mm to the plate, -65 deg collides; the nearest squares need -57.3 deg) until this is done.

## D. Fasteners (what is needed and what is not)

- **Spring anchors need no screws, holes or nuts.** They are printed into the shoulder bracket and the upper arm. The hooks go on printed pins.
- Servo horn screws and servo screws are the stock ones (LeRobot SO-101 assembly guide: M3 x 6 mm for horns and links, M2 x 6 mm for servos). The long links have the same mounts, so the same screws; there is nothing to buy.
- Base plate: 2 x M5 bolts (20 mm) with washers and nuts, or #10 wood screws, through the base's own slots. **TO CHECK:** mark through the printed base onto the plate; the slot size (about 9 x 17.5 mm) and position come from the STL, not from a measured part.
- Plate hold-downs: four #8 x 45 mm wood screws, one in each corner 20 mm in from the edges, into a bench board; required pull at most 72 N per screw on the follower and 68 N on the leader (allowable about 250 N, an assumption of the stability study). **TO CHECK:** the screws hold in your bench board; clamps at the rear edge do not work.

## E. Cables

- The elbow and wrist-flex cables need about +300 mm vs stock for the long links (arm agent). **TO CHECK:** measure the cable path with the arm folded and fully stretched before cutting or buying; leave slack at the elbow and both ends of the forearm.
- Keep every cable on the other side of the rails from the spring (cables are not modelled in the clearance check): the spring plane is on the +y side, so route cables on the -y side or inside the plate window, and tie them to the plate.
- Amazon does not sell a confirmed STS3215 cable of this length (see the shopping list in `README.md`); buy from the servo seller or crimp your own.

## F. Power

- Each arm: one 12 V, 5 A or higher supply (5.5 x 2.1 mm barrel plug, centre positive) into the Waveshare Bus Servo Adapter (A), which accepts 9-12.6 V. Two supplies, two boards. Never connect a 12 V supply to a 7.4 V bus.
- **TO CHECK:** polarity of the plug (centre positive), voltage under load with a meter (a sagging supply makes the servo reset), and servo temperature after 10 minutes near full reach.

## G. Spring

- The spring must be tested before it is used: rate, free length and that it does not take a set at the working extension. Procedure in `README.md` (hang-weight test). **TO CHECK ON THE REAL ARM:** shoulder current at a stretched pose with and without the spring.
- The listings do not state the spring's rate, initial tension or maximum load; they must be measured. The arm agent has asked for the spring's own spec; none can be quoted from the listing.

## H. Order of operations

1. Fit gauges (`0_fit_gauges`) and the wrist camera mount; check the servo pockets.
2. Print ONE long upper arm **with the spring ear** and test fit on a shoulder; measure sag.
3. Print the other three links and the two shoulder brackets (one per arm).
4. Assemble the follower: shoulder bracket on the pan servo, upper arm, forearm, cables, spring (arm resting leaning back, hook on the base pin first, then the arm pin).
5. Base plate: screw the plate down at its four corners, bolt the base to it.
6. Calibrate (LeRobot) and update the URDF; run the sag, clearance and current checks above.
7. Leader the same way (its own spring and 12 V supply), droop and stiffness checks in `LEADER.md`.

## I. Two-piece (spliced) links (issue #60)

| Check | How | Result |
| --- | --- | --- |
| Every piece fits the Prusa MK3S+ (250 x 210) straight with at least 10 mm margin, and a 180 x 180 bed | `tests/test_lengthen_link.py::test_split_links_fit_the_mk3s_straight_and_match_the_one_piece_link`; `drawings/split_bed_fit.png` | pass: pieces 144 x 52, 152 x 70, 154 x 65, 140 x 52 mm |
| Pieces watertight, plates and bolts counted | same test (4 plates, 8 bolts per link) | pass |
| Assembled split link equals the one-piece STL | `tools/split_link.py --check` / `tools/build_split.py`: every point of the one-piece surface to the assembled link | mean 0.005-0.007 mm; max 2.8 / 3.0 mm at the screw-head counterbores; the plates are cut from the one-piece mesh so the outline is identical |
| Splice position | in the constant-section span, away from the servo pockets and the spring ear (the cut is 130 mm / 140 mm from the end); plates overlap the cut by 48 mm each side (2 x the 24 mm rail depth) | by construction |
| Joint centres unchanged | the assembled link has the same outline and the same end features as the one-piece link, so `make_arm.py --preset long` (+140 / +150) stays valid | by construction |
| **TO CHECK ON THE REAL PARTS** | fit of the tenon (0.15 mm clearance), nut pockets (nyloc nuts 4 mm high), plate seating (no rocking), then clamp the assembled link and compare its sag with the one-piece upper arm | not done |
| **FE** | the structural agent (#53) analyses the splice (bolt bearing, tenon, slip, stiffness, TCP droop, creep) | pending |
