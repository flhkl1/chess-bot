# Print kit: the long SO-101 for the chess robot (issue #32)

> **STATUS: Design final. Pending before printing everything:**
> (1) the structural FEA PASS table ([#53](https://github.com/flhkl1/chess-bot/issues/53), `docs/STRUCTURAL_VERIFICATION.md`);
> (2) ~~the real-mesh grasp check for c7-f7 in the start position~~ **DONE 2026-11-18**: all 32 start-position pieces plan collision-free on the long arm with the pan axis >= max(100 mm, border + 50 mm) (IK sim, [#28](https://github.com/flhkl1/chess-bot/issues/28); `layout.recommended_gap()`, PR #62);
> (3) the measured spring rate (hang-weight test in the README section "Choosing and testing the spring").
> (4) the splice FE for the two-piece links (structural agent, [#53](https://github.com/flhkl1/chess-bot/issues/53)) before printing the two-piece version;
> (5) the anti-tip verification ([#61](https://github.com/flhkl1/chess-bot/issues/61)): the base hold-down below (4 corner screws) is the current recommendation; a no-screw variant for demo tables and a free-base physics check are in progress, and the capacities are still assumptions until measured.
> **Until then, print only the fit gauges and ONE upper arm, and measure its fit and sag.**
>
> **PRINTER CHOICE (issue #60): the one-piece long links (282.2 / 280.7 mm) fit only the Bambu X1C, diagonally. A TWO-PIECE version of both links exists (`stl/split/`): every piece fits a Prusa MK3S+ (250 x 210 mm) straight with at least 10 mm margin, and also a 180 x 180 mm bed.** One-piece on the X1C is stiffer and preferred if the structural FE says the splice costs too much; two-piece on any printer with a bed of at least 210 mm otherwise. The splice FE (bolts, tenon, slip, TCP droop) is pending (#53). See "Two-piece links" below.
>
> **FINAL size (57 mm study, #31 / PR #52, 2026-11-18): upper arm stock +140 mm (plate 282.2 mm), forearm stock +150 mm (plate 280.7 mm), one arm, the same 6 joints**, identical on the follower and the leader.
> Why: the minimum extension (290 mm in total) that keeps every square at 15 degrees tilt or less on 57 mm squares with a 51 mm board border (the USCF maximum), a base-position error of +-10 mm and a board yaw of +-1 degree. 140/150 was chosen from the tied window pairs so both plates are almost the same length. The +125 mm and +150/+150 files are kept in `stl/candidates/` as alternatives; the +50 mm "Extended" links are superseded.
> **Print ONE link first** (the upper arm), check fit and sag, then the rest. Each arm also needs a spring, a reprinted shoulder bracket with the spring strut, and a base plate: see "Shoulder spring, printed anchors, base plate and shopping list" below, and `VERIFY.md`. **Both plates fit only the Bambu X1C, diagonally; neither fits the Prusa MK3S+ (limit about 262 mm).**

Everything to print the long SO-101 at Supernode, Cory Hall. The 6-DoF parts stay in `upstream/` only.

**The short version.** The long arm differs from the stock SO-101 in exactly **two printed parts per arm** (upper arm and forearm); the leader needs the same two. Print the fit gauges and one link first, then the rest, and reuse everything else from the current arm.
On the Bambu X1C at Supernode that is about 12 h 14 m and 340 g of PLA per arm (three prints of 3.5-5.5 h: upper arm, forearm and shoulder bracket with the spring strut; the links are too long to share a bed, and the 282 mm upper arm does not fit the MK3S+).

| Start here | |
| --- | --- |
| `PRINT_DAY.md` | one-page checklist: what to bring, print order, time, what to do if a print fails |
| `PARTS.md` | parts table: file, name, qty, new/replaced/reused, material, time, grams, needed or optional |
| `PRINT_SETTINGS.md` | exact settings, orientation, supports, servo-pocket fit test, warping |
| `SUPERNODE.md` | the printers (Bambu X1C, Prusa MK3S+), access, training, what is not stated |
| `BOM.md` | screws, servos (all 12 V, already owned), supplies, cables, torque margin, the "belts" claim (false), 6-DoF extras |
| `stl/split/`, `tools/split_spec.json` | **two-piece links** (pieces A, B and the splice plates for each link), assembled versions for the FE, the splice numbers |
| `LENGTHENING.md` | how the +140 / +150 mm links were made (mesh tool, validated against upstream) and how to change the length again |
| `LEADER.md` | **the long leader (required)**: verified identical links, leader-only differences, droop and spring, stiffness, cables, calibration |
| `VERIFY.md` | **"double check everything will work"**: scripted checks, bed fit, fasteners, cables, power, spring, order of operations |
| `drawings/` | base plate drawing (PNG and SVG) |
| `ASSEMBLY.md` | order of operations, differences from stock, calibration, software, checklist |
| `SOURCES.md` | upstream licences, commits, what we derived, **why there is no CAD** |
| `stl/` | the files to print (oriented, on the bed): `long_arm/` (the final links), `optional/`, `stock_oriented/`, `candidates/` and `superseded_extended_50mm/` (not for printing) |
| `slicer/` | OrcaSlicer 3MF projects for X1C and MK3S+, estimates (JSON) |
| `upstream/` | untouched upstream files (both Apache-2.0): rabhishek100 STLs, SO-ARM100 STL + STEP |
| `tools/` | scripts that regenerate `stl/`, `slicer/`, the tables and the renders |

Slide deck of every part as oriented for printing, with parts list and totals first:

```bash
cd results/print_kit/feh && feh -F -Z --sort name --caption-path captions   # c toggles the caption
```

## Facts worth knowing up front

- **No CAD exists upstream for the links** (STL only); the +140 / +150 mm links are made from the upstream meshes by `tools/lengthen_link.py` (`LENGTHENING.md`). Closest real CAD: SO-ARM100's stock `Upper_arm_SO101.step` / `Under_arm_SO101.step`. See `SOURCES.md`. We did not fake a STEP file.
- **Belts and idlers in rabhishek100's README are not real** for the SO-101 (direct-drive servos). Nothing to tension.
- **The leader gets the same long links** and it is not a drop-in: its shoulder gravity torque is about 1.9-2.2 N*m at full stretch (stock about 0.85-0.97), so **both arms need a shoulder gravity spring** (`LEADER.md`, `BOM.md`).
- **The links are 150 mm longer each**: much more torque on the shoulder and elbow (12 V servos on shoulder_lift and elbow_flex, a spring), cables about +300 mm, a new URDF (`src/robot/arms/make_arm.py --preset long`), a base plate, and **the shared pi0.5 checkpoint was trained on a stock arm** (see `ASSEMBLY.md`).
- **Nothing here has been test-printed.** Estimates and 3MFs come from OrcaSlicer 2.5.1; gauge-test before the real parts.
- **Supernode does not state** its filament, booking or unattended-print rules. Bring PLA and ask (`SUPERNODE.md`).

## Two-piece (spliced) links: for printers with a bed smaller than 282 mm

User: "remember there are 3d print bed limits!" The one-piece links sit on the X1C bed diagonally (12.5 / 16.8 mm to spare) and do not fit the MK3S+ at all, which ties the build to one printer and to long diagonal prints at the bed corners (warping, adhesion). So both long links (upper arm +140 mm, forearm +150 mm) also exist in two pieces, for the follower and the leader (same files).

| Link | Piece | Size on the bed (mm) | X1C | MK3S+ | |
| --- | --- | --- | --- | --- | --- |
| Upper arm (with the spring ear) | A (elbow side) | 144 x 52 | 2 h 33 m, 61 g | 6 h 10 m, 58 g | print one of each |
| | B (shoulder side, ear, 6 perimeters) | 152 x 70 | 3 h 06 m, 85 g | 7 h 38 m, 81 g | |
| | 4 splice plates (one print) | 96 x 18 x 5 each | 56 m, 25 g | 2 h 01 m, 23 g | |
| Forearm | A | 154 x 65 | 2 h 00 m, 51 g | 4 h 53 m, 49 g | |
| | B | 140 x 52 | 1 h 47 m, 50 g | 4 h 29 m, 47 g | |
| | 4 splice plates (one print) | 96 x 10 x 5 each | 40 m, 15 g | 1 h 27 m, 14 g | |

Per link the split version costs about 1 h 15 m and 14-17 g more on the X1C than the one-piece link (upper arm 6 h 35 m, 171 g against 5 h 19 m, 157 g with 6 perimeters; forearm 4 h 26 m, 116 g against 3 h 27 m, 103 g). OrcaSlicer 2.5.1 estimates, 0.2 mm layers, 4 walls (6 for the upper arm piece with the ear), tree supports, PLA; not measured.

**The splice** (all numbers in `tools/split_spec.json`; made by `tools/split_link.py`, `tools/build_split.py`):
- **Where:** a butt cut across the link, 130 mm (upper arm) and 140 mm (forearm) from the elbow end, in the constant-section span: away from the servo pockets, the elbow and wrist ends, and the spring ear (the ear is in piece B). The shoulder-lift torque is highest at the shoulder end, so the splice sits on the low-moment part of the link.
- **Key:** a printed tenon on piece A (14 mm long, 12 mm wide on the upper arm, 4 mm on the 10 mm-wide forearm rails, 8 mm high, 45-degree V underside so it prints without support) into a mortise in piece B with 0.15 mm clearance. It stops the halves rotating or shifting.
- **Fish plates:** four per link (one on each thickness face of each of the two rails), 96 mm long (about 2 x the 24 mm rail depth on each side of the cut: 48 mm), 5 mm thick, **inset flush** into 5 mm pockets so the outer shape does not change. The plate is cut from the one-piece mesh, so the rail outline and rounded edges match exactly; there is a 0.15 mm gap at both plate ends only.
- **Bolts:** **8 x M3 x 20 mm socket cap screws and 8 M3 nyloc nuts per link**, four per rail at 20 and 38 mm each side of the cut. Hole 3.4 mm; head counterbore 6.2 x 3 mm in the top plate; the nyloc nut sits in a 6.1 mm across-flats x 4.2 mm hex pocket in the rail core, ring side toward the bottom plate; the screw tip ends inside the bottom plate hole (flush surface).
- **Assembly of one link:** (1) drop the 8 nuts into the hex pockets of the cores from the bottom side; (2) lay the two bottom plates in their pockets; (3) turn the link over, push the tenon into the mortise, lay the two top plates; (4) 8 screws from the top, tighten to firm, not to crush the PLA. Check the plates sit flush and the link is straight against a ruler.
- **Layer direction and orientation:** same as the one-piece links (flat on the bed, thickness up); the splice plates print flat with the counterbores up.
- **Same geometry:** the assembled link has the same joint centres as the one-piece STL, so `make_arm.py --preset long` (+140 / +150) stays valid. Overlay check: every point of the one-piece surface lies within 0.005-0.007 mm on average of the assembled link; the worst deviation is 2.8 mm (upper arm) and 3.0 mm (forearm) at the screw-head counterbores (`tests/test_lengthen_link.py`, `tools/build_split.py`).
- **Not done:** the FE of the splice (#53 agent has the geometry), a real printed test, and any extra stiffness test: the one-piece link is stiffer than any spliced one. If the FE finds the splice too soft or the bolts overloaded, the options are 6 bolts per rail, longer plates, or a thicker core.
- Renders (assembled and exploded, bed fit): `results/print_kit/feh/40_split_*.png`, `41_split_*.png`, `42_split_bed_fit.png`, `drawings/split_bed_fit.png`.

## Shoulder spring, printed anchors, base plate and shopping list

Everything for the spring and the base lives here (and is repeated where needed in `BOM.md`, `ASSEMBLY.md`, `PRINT_DAY.md`, `VERIFY.md`). All of it is a **first design, untested on hardware**: the spring spec and the anchor positions come from the 57 mm study (#31, PR #52, validated there in MuJoCo as a tendon); the printed anchors, the spring picks and the plate are ours.

### 1. The spring (spec from #31)

One extension spring per arm, follower and leader identical, in the arm plane (shoulder_lift axis at the origin, r forward, z up, pan 0, lift 0).

| Quantity | Value |
| --- | --- |
| Rate | **0.306 N/mm** (1.75 lbf/in) |
| Hook-to-hook free length | **70 mm**, initial tension at most 2 N |
| Working length / force | 54 to about 143 mm, up to **24.2 N** (slack below 70 mm, which is fine: the arm is within about 30 degrees of vertical there) |
| At the hard stops of the lift range | 173 mm and 31.7 N, so rate the spring for **at least 40 N and 180 mm extended without set** (2.5 x free length). If one spring cannot, use two in series (0.61 N/mm and 35 mm free length each) |
| Base hook point | **110 mm behind and 40 mm above** the lift axis, on the pan-rotating shoulder bracket (not on the plywood) |
| Arm hook point | **58 mm along the upper arm and 25 mm behind its centreline** (the back face of the plate is 12.25 mm from the centreline, so the hook stands 13 mm clear) |
| Effect (arm agent) | peak static shoulder torque, follower 2.23 to 1.09 N*m; leader 1.91 to 0.77 N*m |

Length of the spring between the two hook points as the shoulder moves (our geometry, hooks at the points above): 54 mm at -45 deg (arm leaning back), 87 mm vertical, 120 mm at +30 deg, 148 mm at +60 deg. With the spec rate the force is 0 below 70 mm, 4.7 N vertical, 13.7 N at +30 deg, 21.6 N at +60 deg.

### 2. The printed anchors: nothing to bolt on

The anchors are printed into two parts that are rebuilt for the long arm anyway, so no screws, no holes, no drilling. Both pins are 45-degree "diamond" bars along y (the lift-axis direction), so they print without supports, with a 3 mm flange at the tip that keeps the hook on.

| Part | What changed vs the stock/long part | Print |
| --- | --- | --- |
| `stl/springs/Rotation_Pitch_SO101_springpost.stl` (qty 2, one per arm; replaces the stock `Rotation_Pitch_SO101`) | a 14 x 22 mm strut from the rear flange of the shoulder bracket (clear of the pan-horn screw at x = 40) up and back to the base hook, 12 mm diamond pin (6 mm radius) with an 18 mm flange pointing to -y | 3 h 28 m on the X1C, 80 g (including 15 g support); printed with the lift-axis direction up so the strut lies in the layers |
| `stl/long_arm/Upper_arm_SO101_plus140_spring.stl` (qty 2; the long upper arm with the ear) | an ear (6 mm thick) on the back face of the -y rail at 58 mm from the lift axis carrying the arm pin | 5 h 19 m on the X1C, 157 g (including 12 g support); the ear grows upward from the back face, with a little tree support |

Where the hooks ride: the spring plane is **y = -18.3 mm** (the middle of the -y rail, exactly the plane the arm agent validated), so the pins sit inside the arm's own width and the arm still prints diagonally on the bed. Pin sizes and loads (design load 100 N, 3 x the 31.7 N peak; hand calculation, PLA 45 MPa yield):
pin 12 mm diamond, lever 7 mm from its root: about 7 MPa; strut 14 x 22 mm over 108 mm: about 15 MPa at 100 N (about 5 MPa at the real 31.7 N); arm ear 6 x 18 mm, 19 mm lever: about 6 MPa at 100 N. Printed along the layers where it matters (strut flat, arm pin horizontal). Use PLA with 4 walls, or PETG for the shoulder bracket if it will sit next to a hot servo.

**Hooking the spring:** open the hook with needle-nose pliers, put it on the pin between the strut/ear and the flange, close it. (A closed machine hook cannot pass the flange.)

Clearance (arm agent, MuJoCo, base hook point against the arm geometry over the arm shapes; worst pose is the upper arm leaning back with the forearm folded): at shoulder_lift -65 deg **-2.8 mm (collision)**, -60 deg 7.4 mm, -57 deg 13.4 mm, -55 deg 17.3 mm, -50 deg 27 mm, -40 deg 46 mm, 0 deg 97 mm, +60 deg 90 mm. The lowest lift the 57 mm board needs is about -57.3 deg (the nearest squares); READY is -39 deg. So the base pin is a **12 mm diamond (6 mm radius)**, because the spring's end hook (about 12 mm outer diameter) wraps it, and **shoulder_lift must be limited in software to at least -57 deg on the follower and in the leader mapping** (do not tighten it: the nearest squares would be lost). My own mesh-distance check is `tools/check_anchor_clearance.py` (low-poly, non-watertight meshes: surface distances only; the arm agent's data is the reference, `results/arm_long/spring_clearance.json` in PR #52).

### 3. Choosing and testing the spring

No listing found on Amazon states a spring rate, initial tension or maximum load, so **the spring must be measured**. From the springs' geometry, the closest match found is an assortment of 22 stainless extension springs, wire 1.2 mm, OD 12 mm, lengths 5 to 12 cm. My estimate from the wire formula (k = G d^4 / (8 D^3 N), G = 79 GPa, not from the listing): about 0.38 N/mm for the 70 mm spring, 0.31 for 80 mm, 0.27 for 90 mm, 0.24 for 100 mm.

**The free length matters as much as the rate** (arm agent, re-simulated with those numbers; peak shoulder torque without a spring is 2.23 N*m):

| rate / free length | peak shoulder torque | cancellation | max force |
| --- | --- | --- | --- |
| 0.30 N/mm at 70 mm | 1.13 N*m | 41% | 25.7 N |
| **0.38 N/mm at 70 mm** | **0.84 N*m** | **52%** | 32.4 N |
| 0.31 N/mm at 80 mm | 1.23 | 32% | 23.3 N |
| 0.27 N/mm at 90 mm | 1.48 | 20% | 17.6 N |
| 0.24 N/mm at 100 mm | 1.66 | 12% | 13.3 N |

A longer free length makes the spring go slack where the arm is near vertical. **Use a spring whose measured rate is at least 0.30 N/mm** and keep the working force at or below 25 N; the 70 mm spring of the pack (estimated 0.38 N/mm) is the best candidate. If you must use a spring with a longer free length, **take up the excess with a non-stretch cord on the arm pin: cord length = measured free length minus 70 mm** (loop the cord on the arm pin and hook the spring to the cord).

Hang-weight test (5 minutes, a 1 kg bag of sugar and a ruler):
1. Measure the free length (hook to hook, outside to outside is fine) with no load.
2. Hang 1 kg (9.81 N). The extension for 0.30-0.38 N/mm should be about **26 to 32 mm** (rate = (9.81 - initial tension) / extension). Rate below 0.30 N/mm (extension over about 33 mm) is too soft.
3. Stretch it by hand to 180 mm and release: it must return to within 1 mm of its free length (no set). If it does not, discard it.
4. Send the measured rate, free length and initial tension to the arm agent (it re-checks the torque curve).

### 4. Base: the plate must be held down at its four corners

**Plywood or MDF, 250 x 250 x 12 mm, about 0.7 kg, cut by hand (not printed): drawing `drawings/base_plate.png` (SVG next to it).** Spec from the stability study (structural agent, PR #54, `results/structural/stability/stability_fix_u140_f150.json`, final +140/+150):

- **Why clamps at the rear edge do not work:** the arm's wrench on the base lifts the plate about its **rear** edge (the gripper pressing on the board, or the leader pulled by hand) and tips it about the **front** edge (arm hanging out). The plate weighs only about 4.4 N, so the restoring moment has to come from the hold-downs. Two rear clamps sit at a 20 mm lever, so they would need 600-800 N each against about 500 N for a hand-tight C-clamp; 61 N spring clamps fail even the static case. Free-standing: safety factor 0.02-0.4.
- **Hold-downs: four, one in each corner, 20 mm in from each edge** (lever to the far pair 230 mm). **#8 (4.2 mm) wood screws about 45 mm long** (at least 18 mm of thread in the bench top), into a **sacrificial bench board or desk**. Required pull at safety factor 2 (1.5 for a fault): **at most 72 N per screw on the follower, 68 N on the leader** (allowable about 250 N, assuming 14 N/mm of thread); shear at most 59 N per screw (allowable 250 N). Alternative: **M4 threaded inserts or T-nuts in an 18 mm plywood bench**, same positions, with M4 bolts and washers (capacity about 600 N). C-clamps are a fallback only and cannot give the corner lever (they only reach desk edges).
- **These capacities are the structural agent's assumptions** (#8 screw withdrawal, hand-tight clamp force), not measured: present them as assumptions and check the screws hold before trusting the arm to them.
- **Pan axis:** 45 mm from the plate's front edge and centred left to right; it passes at the plate centre as well, but the 45 mm placement adds about 10% to the load (79 N per screw: follower collision stall, leader hand pull 72 N). The study says to keep 45 mm. **The pan axis should be 100 mm from the nearest board edge** (structural agent: with 100 mm instead of 70 mm all 128 grasp/carry poses are reachable at 15 degrees or less, the shoulder torque keeps one sign at all of them, and the lowest shoulder lift is -49.5 degrees; the 70 mm layout needs -66.5 degrees, beyond the -57 degree soft limit and the pin clearance). With the pan axis 45 mm from the plate edge, the plate's front edge is then 55 mm from the board edge.
- **Spring strut sweep:** the base hook sweeps an 80 mm radius behind the pan axis; the rear screws are about 185 mm behind it (205 mm to the plate's rear edge, less 20 mm), outside that circle. The structural agent did not model the strut geometry itself.
- **Plate tilt under the screws:** at most 0.06 degrees (about 0.7 mm TCP error).
- The base has no bolt holes in the STL; it has two slots about 9 x 17.5 mm. Fasten the base to the plate by setting the printed base on it, marking through the slots, drilling, and bolting with 2 x M5 x 20 mm bolts, washers and nuts (or #10 wood screws).
- **Shared sheet instead of a plate** (also passes, not needed for stability): 18 mm ply, 600 x 600 mm (3.9 kg), follower plus board (about 1.5 kg including pieces and clock; board 456 mm, centred about 70 mm in front of the pan axis, pan axis 60 mm from the rear edge). Free-standing it slides under the dynamic and fault loads (friction safety factor 0.04-0.43 at a friction coefficient of 0.3) and tips in a fault, so it still needs hold-down: **4 corner #8 screws 30 mm in from the corners (at most 43 N each) or two 500 N rear C-clamps (at most 383 N of 500 N, tight)**. Two robots facing each other on 900 x 600 x 18 mm (5.8 kg): two rear clamps fail (679 N); 4 end C-clamps (2 per short edge) or 4 corner screws pass (at most 38 N each).

### 5. Shopping list (plain Amazon product URLs, no affiliate tags; availability and prices not checked)

| Item | Qty | Link | Notes |
| --- | --- | --- | --- |
| Extension spring assortment, 22 pcs, 1.2 mm wire, 12 mm OD, 5-12 cm | 1 | https://www.amazon.com/clp/B0D1N3DKYJ | the best geometric match found; test as above. A pack gives you a spare per arm |
| Stiffer extension springs, 1.5 mm wire, 15 mm OD, 40-100 mm, 2 pcs | optional | https://www.amazon.com/Compression-Stainless-Diameter-Extension-40-100mm/dp/B09VPQVGN5 | second source; estimated 0.4-0.7 N/mm, **too stiff alone**; only if the first pack measures too soft |
| 12 V 5 A DC supply, UL listed, 5.5 x 2.1 mm | 2 (one per arm) | https://www.amazon.com/12V-5A-Universal-100-240V-Converter/dp/B0C464B3MH and https://www.amazon.com/100-240V-Supply-Adapter-Switching-5-5x2-1mm/dp/B014W2ZC68 | check centre positive and 12 V with a meter |
| Baltic birch plywood, 12 mm, 12 x 12 in (305 mm), custom sizes available | 1 | https://www.amazon.com/12mm-Baltic-Birch-Plywood-Sheets/dp/B07NQQNS7B | cut to 250 x 250; or MDF/plywood from a hardware store |
| #8 x 1-3/4 inch (44 mm) wood screws, 4 per robot | 1 pack of 100 | https://www.amazon.com/Phillips-Flat-Screws-Stainless-Steel/dp/B00FAV6CBU (stainless) or https://www.amazon.com/clp/B000H5YBV2 (zinc steel) | one per plate corner, 20 mm in from each edge; add a washer if the plate is thin |
| Bench board to screw into: 18 mm plywood or the desk top | 1 | hardware store | a sacrificial board; the screws need at least 18 mm of thread in it |
| **Alternative to the screws:** M4 threaded inserts for wood (hex drive) with M4 bolts and washers, 4 per robot | 1 kit | https://www.amazon.com/Threaded-Inserts-Assortment-Hardwoods-Furniture/dp/B0DSJ9KJ34 (121-piece M4-M10 assortment; no bolts in the pack, buy M4 x 16 bolts and washers separately) | capacity about 600 N each in an 18 mm plywood bench |
| 4 inch C-clamps (fallback only, desk edges) | optional | https://www.amazon.com/clp/B07ZWF1RQR | cannot give the corner lever |
| M5 stainless bolts with nuts and washers (M5 x 20) | 1 kit | https://www.amazon.com/Screws-Assortment-Stainless-Washers-Combination/dp/B0F3XV8NYZ | for the base plate; anchors need no screws |
| 3-pin servo cables, about 300 mm longer than stock | 3 per arm | **no confirmed Amazon listing**: STS3215 uses a 3-pin 2.54 mm Molex 5264-style connector (pin 1 GND, pin 2 VCC, pin 3 signal per one listing's servo sheet); generic RC "JR" extensions will not fit | buy from the servo seller, or crimp pre-crimped 22 AWG KK 254 / 5264 cable: https://www.amazon.com/Keszoox-Connector-Assortment-Compatible-Pre-Crimped/dp/B0DCYYWZT7 (check the cable length and housing before buying) |
| 12 V STS3215 servos (already owned) | - | for reference: https://www.amazon.com/DIYmall-STS3215-Magnetic-Encoder-Robotic/dp/B0FGNTDV3Y | not needed |

The links come from search results and were not opened in a browser by us; check each page's size, rating and material before ordering.

## 6-DoF variant (not chosen)

`upstream/rabhishek100/stl_files/so101_6dof/SO101_dof6_modified_links_mod.stl` is a single mesh of 4 bodies (not watertight). It has not been split, oriented or sliced
for this kit because #31 chose long links (the 6-DoF upper arm is stock length, so it does not reach further). It adds one STS3215 (bus ID 7) and needs rabhishek100's LeRobot plugin.
Open question upstream: that servo's gear ratio (issue #2 on his repo, unanswered).

## Regenerate

```bash
python -I hardware/so101_extended_print/tools/build_oriented.py     # needs trimesh numpy scipy
```
(see `slicer/README.md` for the slicer steps).

## Results & presentation

- Deck (committed, 25 slides, overview `00_overview.png`): [results/print_kit/feh/](../../results/print_kit/feh/); open it with the command near the top of this page.
- Why this arm: [arm choice](../../src/robot/arms/README.md) and [RESULTS.md](../../RESULTS.md) entry "Arm choice".
- Issue [#32](https://github.com/flhkl1/chess-bot/issues/32), PRs #36, #41, #43, #46 (merged).
- Related: the 57 mm reach and statics/FEA study (branch `arm-57mm`, PR #44, in progress), the pi0.5 retrain for this arm (branch `pi05-extended`, PR #40, in progress), [board geometry](../../docs/board_geometry.md).
- All decks: [docs/PRESENTATIONS.md](../../docs/PRESENTATIONS.md). Project index: [README](../../README.md#subprojects).
