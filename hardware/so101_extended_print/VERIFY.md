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
| Upper arm with spring ear + pin | 282 x 67 x 44.5 | fits diagonally (Orca arranges it; bounding box at 45 degrees about 255 mm, tight) | **does not fit** (Orca refuses) |
| Forearm | 281 x 65 x 24 | fits diagonally | fits (Orca) |
| Shoulder bracket with spring strut | 135 x 148 x 46 | fits | fits |
| Fit gauges, wrist camera mount | under 70 x 45 x 35 | fits | fits |
| A1 mini (180 mm bed), anything under 270 mm | | not possible | not possible |

Each long link is **one plate**; two do not share a bed. The plates in `slicer/` were arranged and sliced by OrcaSlicer 2.5.1, which reports an error if a part is outside the volume.

## C. Spring hook clearance and motion (script + arm agent's tendon model)

- `tools/check_anchor_clearance.py` moves shoulder_lift (-90..+90 deg) and elbow_flex (-90..+90 deg) of the arm model and measures the minimum distance of the base strut/pin to the arm and of the arm ear/pin to the shoulder parts. Its numbers are surface distances on low-poly, non-watertight meshes, so the arm agent's MuJoCo data is the reference (quoted in `README.md`); a run of this script was started but not finished, so no result file is committed.
- The arm agent measured the base hook point against the arm geometry (clearance 13.4 mm at -57 deg, 7.4 mm at -60, -2.8 mm at -65) and asked for a 12 mm base pin; that diamond could not take the hook of the 12 mm OD spring (issue #104), so the pins are now octagons 6.49 mm across corners with a collar and flange (see README section 2; `python tools/spring_hook_fit.py` prints the hook fit, pin stress and bed check). It also validated the **spring path** (not our printed meshes): at least 7.6 mm from every arm collision geom for shoulder_lift -60..+60 deg (worst at -60 deg, elbow -90 deg), and it asked for our meshes to be run through the same check. **Please forward `stl/springs/world/*.stl` to it.**
- Pan: the strut tip sweeps a circle of 79.6 mm radius behind the pan axis; that is why the base plate drawing shows it, and why nothing (cables, a screw) may sit behind the arm within 80 mm of the pan axis.
- **TO CHECK ON THE REAL ARM:** with the arm powered off, move shoulder_lift through its whole range by hand with the spring fitted and watch for any rub, hook rubbing on the rails, or the spring touching the cables. Software limit shoulder_lift >= -57 deg (arm agent: -60 deg leaves 7.4 mm to the plate, -65 deg collides; the nearest squares need -57.3 deg) until this is done.

## D. Fasteners (what is needed and what is not)

- **Spring anchors need no screws, holes or nuts.** They are printed into the shoulder bracket and the upper arm. The hooks go on printed pins.
- Servo horn screws and servo screws are the stock ones (LeRobot SO-101 assembly guide: M3 x 6 mm for horns and links, M2 x 6 mm for servos). The long links have the same mounts, so the same screws; there is nothing to buy.
- Base plate: 2 x M5 bolts (20 mm) with washers and nuts, or #10 wood screws, through the base's own slots. **TO CHECK:** mark through the printed base onto the plate; the slot size (about 9 x 17.5 mm) and position come from the STL, not from a measured part. **Update (hardware agent, PR #119): do not rely on the base's slots.** The stock `Base_SO101` slots (5 x 8.7 mm diamonds in the STL) look like lightening vents, not mounting slots, and their positions were never measured on the real part (our STL registration was 6.8 mm loose). Use the printed **base capture frame** instead (`stl/base_frame/Base_capture_frame.stl`, `tools/build_base_frame.py`): it wraps the base flange with 0.3 mm clearance, presses it down with lips, and bolts to the plate through four M5 lugs outside the base outline; no measured slot needed.
- Plate hold-downs: four M4 bolts with O12 washers through a fixed, solid bench top with nuts below, or M4 T-nuts with the flange on the underside, 20 mm in from each edge (>= 1 kN each, an assumption of the stability study, PR #66 and its red-team follow-up); plain #8 screws fail the leader yank and clamps alone are not allowed. **TO CHECK:** the luggage-scale test of `docs/ANTI_TIP.md`; the strut (real STL, 94.9 mm sweep radius) clears the nearest corner screw (108 mm from the pan axis) by about 7 mm.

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
5. Base plate: hold the plate down at its four corners (M4 through-bolts or underside T-nuts into a fixed solid bench; never #8 screws), bolt the base to it, run the luggage-scale test.
6. Calibrate (LeRobot) and update the URDF; run the sag, clearance and current checks above.
7. The leader stays stock: calibrate it as before and check the follower mirrors it joint for joint (`docs/LEADER_STOCK.md`).

## I. Two-piece (spliced) follower links (issues #60, #67; the leader stays stock)

| Check | How | Result |
| --- | --- | --- |
| Every piece fits the Prusa MK3S+ (250 x 210) straight with at least 10 mm margin, and a 180 x 180 bed | `tests/test_lengthen_link.py::test_split_links_fit_the_mk3s_straight_and_match_the_one_piece_link`; `drawings/split_bed_fit.png` | pass: pieces 140 x 52, 158 x 70, 156 x 65, 140 x 52 mm |
| Pieces watertight; 4 plates, 8 clamp bolts and **8 dowel pins** per link; dowel hole printed under 3.0 mm and reamed to 3.0 mm; plates 116 mm, tenon 16 mm | same test | pass |
| Assembled split link equals the one-piece STL | `tools/build_split.py`: every point of the one-piece surface to the assembled link | mean 0.006-0.009 mm; max 2.9 mm at the screw-head counterbores |
| Splice position | in the constant-section span (cut 124 mm / 140 mm from the elbow end), away from servo pockets and the spring ear; plates reach 58 mm each side of the cut (2.4 x the 24 mm rail depth) | by construction |
| Joint centres unchanged | same outline and end features as the one-piece link, so `make_arm.py --preset long` stays valid | by construction |
| **TO CHECK ON THE REAL PARTS** | fit of the tenon (0.15 mm clearance), nut pockets, plate seating; reaming the dowel holes to 3.0 mm and pressing the pins in; re-torque after 1 hour and 1 week; compare the assembled link's sag with the one-piece | not done |
| **FE** | structural agent (#53): splice PASS if the dowel holes are reamed to zero slop (bearing SF >= 14.7, pin shear SF 55, 0.17 mm TCP at stall; a 0.1 mm loose fit would be 1.9 mm). The leader-specific upright yoke pieces are not used (the leader stays stock; `stl/candidates/leader_long_not_used/`) | partly pending |
