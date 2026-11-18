# Print kit: the long SO-101 for the chess robot (issue #32)

> **FINAL size (57 mm study with board borders, #31 / PR #52, 2026-11-18): stock +150 mm per link, one arm, the same 6 joints** (upper arm 292.2 mm, forearm 280.7 mm), identical on the follower and the leader.
> Why +150: every square at 15 degrees tilt or less on 57 mm squares needs the pan axis 75-100 mm from the playing area (board borders are 25-50 mm); +125 mm falls 1-2 mm short at a 40-50 mm border and is kept as `stl/candidates/long125/` (enough up to a 30 mm border). The +50 mm "Extended" links are superseded.
> **Print ONE link first** (the upper arm), check fit and sag, then the rest. Each arm also needs a spring, a reprinted shoulder bracket with the spring strut, and a base plate: see the section "Shoulder spring, printed anchors, base plate and shopping list" below, and `VERIFY.md`.

Everything to print the long SO-101 at Supernode, Cory Hall. The 6-DoF parts stay in `upstream/` only.

**The short version.** The long arm differs from the stock SO-101 in exactly **two printed parts per arm** (upper arm and forearm); the leader needs the same two. Print the fit gauges and one link first, then the rest, and reuse everything else from the current arm.
On the Bambu X1C at Supernode that is about 12 h 15 m and 324 g of PLA per arm (three prints of 3.5-5.5 h: upper arm, forearm and shoulder bracket with the spring strut; the links are too long to share a bed, and the 292 mm upper arm does not fit the MK3S+).

| Start here | |
| --- | --- |
| `PRINT_DAY.md` | one-page checklist: what to bring, print order, time, what to do if a print fails |
| `PARTS.md` | parts table: file, name, qty, new/replaced/reused, material, time, grams, needed or optional |
| `PRINT_SETTINGS.md` | exact settings, orientation, supports, servo-pocket fit test, warping |
| `SUPERNODE.md` | the printers (Bambu X1C, Prusa MK3S+), access, training, what is not stated |
| `BOM.md` | screws, servos (all 12 V, already owned), supplies, cables, torque margin, the "belts" claim (false), 6-DoF extras |
| `LENGTHENING.md` | how the +150 mm links were made (mesh tool, validated against upstream) and how to change the length again |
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

- **No CAD exists upstream for the links** (STL only); the +150 mm links are made from the upstream meshes by `tools/lengthen_link.py` (`LENGTHENING.md`). Closest real CAD: SO-ARM100's stock `Upper_arm_SO101.step` / `Under_arm_SO101.step`. See `SOURCES.md`. We did not fake a STEP file.
- **Belts and idlers in rabhishek100's README are not real** for the SO-101 (direct-drive servos). Nothing to tension.
- **The leader gets the same long links** and it is not a drop-in: its shoulder gravity torque is about 1.9-2.2 N*m at full stretch (stock about 0.85-0.97), so **both arms need a shoulder gravity spring** (`LEADER.md`, `BOM.md`).
- **The links are 150 mm longer each**: much more torque on the shoulder and elbow (12 V servos on shoulder_lift and elbow_flex, a spring), cables about +300 mm, a new URDF (`src/robot/arms/make_arm.py --preset long`), a base plate, and **the shared pi0.5 checkpoint was trained on a stock arm** (see `ASSEMBLY.md`).
- **Nothing here has been test-printed.** Estimates and 3MFs come from OrcaSlicer 2.5.1; gauge-test before the real parts.
- **Supernode does not state** its filament, booking or unattended-print rules. Bring PLA and ask (`SUPERNODE.md`).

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
| `stl/springs/Rotation_Pitch_SO101_springpost.stl` (qty 2, one per arm; replaces the stock `Rotation_Pitch_SO101`) | a 14 x 22 mm strut from the rear flange of the shoulder bracket (clear of the pan-horn screw at x = 40) up and back to the base hook, 16 mm diamond pin with a 22 mm flange pointing to -y | 3 h 32 m on the X1C, 81 g (including 15 g support); printed with the lift-axis direction up so the strut lies in the layers |
| `stl/long_arm/Upper_arm_SO101_plus150_spring.stl` (qty 2; the long upper arm with the ear) | an ear (6 mm thick) on the back face of the -y rail at 58 mm from the lift axis carrying the arm pin | 5 h 16 m on the X1C, 140 g (including 12 g support); the ear grows upward from the back face, with a little tree support |

Where the hooks ride: the spring plane is **y = -18.3 mm** (the middle of the -y rail, exactly the plane the arm agent validated), so the pins sit inside the arm's own width and the arm still prints diagonally on the bed. Pin sizes and loads (design load 100 N, 3 x the 31.7 N peak; hand calculation, PLA 45 MPa yield):
pin 16 mm diamond, lever 7 mm from its root: about 3 MPa; strut 14 x 22 mm over 108 mm: about 15 MPa at 100 N (about 5 MPa at the real 31.7 N); arm ear 6 x 18 mm, 19 mm lever: about 6 MPa at 100 N. Printed along the layers where it matters (strut flat, arm pin horizontal). Use PLA with 4 walls, or PETG for the shoulder bracket if it will sit next to a hot servo.

**Hooking the spring:** open the hook with needle-nose pliers, put it on the pin between the strut/ear and the flange, close it. (A closed machine hook cannot pass the flange.)

Clearance: `tools/check_anchor_clearance.py` measures the anchors against the arm model over the lift/elbow range (result in `RESULTS_ANCHOR_CLEARANCE.txt`). At lift = -60 deg the arm plate passes about 8 mm from the base hook point, so **keep shoulder_lift at or above -60 deg in software** (the arm agent's board-reaching range is -60..+60).

### 3. Choosing and testing the spring

No listing found on Amazon states a spring rate, initial tension or maximum load, so **the spring must be measured**. From the springs' geometry, the closest match found is an assortment of 22 stainless extension springs, wire 1.2 mm, OD 12 mm, lengths 5 to 12 cm. My estimate from the wire formula (k = G d^4 / (8 D^3 N), G = 79 GPa, not from the listing): about 0.38 N/mm for the 70 mm spring, 0.31 N/mm for the 80 mm one, 0.27 for 90 mm, 0.24 for 100 mm. Pick the spring from the pack whose **measured rate is closest to 0.306 N/mm**, and prefer a free length near 70 to 80 mm.

Hang-weight test (5 minutes, a 1 kg bag of sugar and a ruler):
1. Measure the free length (hook to hook, outside to outside is fine) with no load.
2. Hang 1 kg (9.81 N). The extension should be about **30 to 32 mm** (rate = (9.81 - initial tension) / extension); accept 26 to 36 mm (0.27 to 0.38 N/mm).
3. Stretch it by hand to 180 mm and release: it must return to within 1 mm of its free length (no set). If it does not, discard it.
4. Send the measured rate, free length and initial tension to the arm agent (it re-checks the torque curve); if the real values are off the spec, it can re-run the tendon model.

### 4. Base plate: cut it, do not print it

**Plywood or MDF, 250 x 250 x 12 mm, about 0.7 kg, cut with a hand saw.** Printing it in tiles would take days and be less stiff. Drawing: `drawings/base_plate.png` (SVG next to it). Layout rules:
- The base footprint is 87 x 110.6 mm with the pan axis 61 mm from its rear edge. The study says the pan axis must be **75-100 mm from the playing area** (the board border is 25-50 mm), so **the plate's front edge may not overhang the border**: put the pan axis about **45 mm from the plate's front edge** and 205 mm from the rear edge (more plate behind the arm also makes it harder to tip forward). Confirm with the arm agent that the stability study allows an off-centre axis.
- The base has no bolt holes in the STL; it has two slots about 9 x 17.5 mm. Mount it by putting the printed base on the plate, marking through the slots, drilling, and bolting with 2 x M5 x 20 mm bolts, washers and nuts (or #10 wood screws).
- Clamp the plate to the table with two 4 inch C-clamps at the rear edge (at least 100 N each; the listed ones are rated 1125 lb).
- Nothing may stand behind the arm within 80 mm of the pan axis (the spring post sweeps that circle).

### 5. Shopping list (plain Amazon product URLs, no affiliate tags; availability and prices not checked)

| Item | Qty | Link | Notes |
| --- | --- | --- | --- |
| Extension spring assortment, 22 pcs, 1.2 mm wire, 12 mm OD, 5-12 cm | 1 | https://www.amazon.com/clp/B0D1N3DKYJ | the best geometric match found; test as above. A pack gives you a spare per arm |
| Stiffer extension springs, 1.5 mm wire, 15 mm OD, 40-100 mm, 2 pcs | optional | https://www.amazon.com/Compression-Stainless-Diameter-Extension-40-100mm/dp/B09VPQVGN5 | second source; estimated 0.4-0.7 N/mm, **too stiff alone**; only if the first pack measures too soft |
| 12 V 5 A DC supply, UL listed, 5.5 x 2.1 mm | 2 (one per arm) | https://www.amazon.com/12V-5A-Universal-100-240V-Converter/dp/B0C464B3MH and https://www.amazon.com/100-240V-Supply-Adapter-Switching-5-5x2-1mm/dp/B014W2ZC68 | check centre positive and 12 V with a meter |
| Baltic birch plywood, 12 mm, 12 x 12 in (305 mm), custom sizes available | 1 | https://www.amazon.com/12mm-Baltic-Birch-Plywood-Sheets/dp/B07NQQNS7B | cut to 250 x 250; or MDF/plywood from a hardware store |
| 4 inch C-clamps, 2-pack | 1 (2 per arm if you clamp two arms) | https://www.amazon.com/clp/B07ZWF1RQR | also https://www.amazon.com/TEKTON-Malleable-C-Clamp-Opening-4017/dp/B000NY6QMO |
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
