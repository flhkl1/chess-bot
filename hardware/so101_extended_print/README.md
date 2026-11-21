# Print kit: the long SO-101 for the chess robot (issue #32)

> **NOT READY TO PRINT (2026-11-20).** The material is now **PLA only on the Bambu X1 Carbon** (user decision), so every ASA-based number in this kit is out of date until #136 is done. Open problems are tracked in **#138**: the PLA recompute (#136), anti-tip finalised with margins (#61), fingertips (#137), the measured spring rate, the real board's dimensions (#5), structural follow-ups (#71) and document consistency. Nothing in this kit is final until those are closed with evidence.

> **MATERIAL: superseded on 2026-11-20 by PLA only on the X1C (#136). Previously (user decision 2026-11-18): ASA on the Bambu X1C for the two long links, the shoulder bracket and the base capture frame** (study and numbers: [`MATERIALS.md`](MATERIALS.md); ready-to-slice Bambu Studio projects in `slicer/bambu_x1c_projects/ASA/`, PLA fallback sets for both printers in `slicer/bambu_x1c_projects/PLA/` and `slicer/prusa_mk3s_projects/PLA/`). **Before print day, confirm with Supernode that ASA may be printed on the X1C (styrene fumes; the site states no policy).** Print the FOREARM first as the warp test (door closed, 5 mm brim). Fallback: PLA, with the pocket-wall temperature logged (`docs/USER_CHECKLIST.md` T7); reprint in ASA if it exceeds 50 C. Everything to print, buy, build and test is in one ordered list: [`docs/USER_CHECKLIST.md`](../../docs/USER_CHECKLIST.md).
>
> **STATUS: NOT final (see the warning above). Earlier pending items:**
> (1) the structural FEA PASS table ([#53](https://github.com/flhkl1/chess-bot/issues/53), `docs/STRUCTURAL_VERIFICATION.md`);
> (2) ~~the real-mesh grasp check for c7-f7 in the start position~~ **DONE 2026-11-18**: all 32 start-position pieces plan collision-free on the long arm with the pan axis >= max(100 mm, border + 50 mm) (IK sim, [#28](https://github.com/flhkl1/chess-bot/issues/28); `layout.recommended_gap()`, PR #62);
> (3) the measured spring rate (hang-weight test in the README section "Choosing and testing the spring").
> (4) the splice FE for the two-piece links (structural agent, [#53](https://github.com/flhkl1/chess-bot/issues/53)) before printing the two-piece version;
> (5) the anti-tip verification ([#61](https://github.com/flhkl1/chess-bot/issues/61)): the base hold-down below (4 corner M4 bolts into T-nuts/inserts; plain #8 screws are not enough, PR #66) is the current recommendation; a no-screw variant for demo tables and a free-base physics check are in progress, and the capacities are still assumptions until measured.
> (6) the bearing-type splice (8 x 3 mm steel dowel pins per link reamed to 3.0 mm; structural FE PASS if the holes are reamed to zero slop, issue #67) applies to the two-piece follower links; the leader-specific upright yoke pieces are **not used** (the leader stays stock).
> **Until then, print only the fit gauges and ONE upper arm, and measure its fit and sag.**
>
> **THE LEADER STAYS STOCK (user decision, 2026-11-18): printing is for the FOLLOWER only**: two long links, the shoulder bracket with the spring strut, the spring and the base plate. The leader keeps its stock links, clamping and servos; teleoperation maps joint angles 1:1, as ALOHA and GELLO do with different-sized leaders (evidence and a simulation demo in [`docs/LEADER_STOCK.md`](../../docs/LEADER_STOCK.md), written by the evidence agent; it exists once its PR is merged). The leader-specific long and upright pieces are kept in `stl/candidates/leader_long_not_used/`; print times and grams below are for one arm, about half of the earlier both-arms numbers.
>
> **PRINTER CHOICE (issue #60): the one-piece long links (282.2 / 280.7 mm) fit only the Bambu X1C, diagonally. A TWO-PIECE version of both links exists (`stl/split/`): every piece fits a Prusa MK3S+ (250 x 210 mm) straight with at least 10 mm margin, and also a 180 x 180 mm bed.** One-piece on the X1C is stiffer and preferred if the structural FE says the splice costs too much; two-piece on any printer with a bed of at least 210 mm otherwise. The splice is now bearing-type (8 dowel pins per link) and the leader's forearm elbow end is printed upright (issue #67); the FE of both is pending (#53). See "Two-piece links" below.
>
> **FINAL size (57 mm study, #31 / PR #52, 2026-11-18): upper arm stock +140 mm (plate 282.2 mm), forearm stock +150 mm (plate 280.7 mm), one arm, the same 6 joints**, for the follower only (the leader stays stock).
> Why: the minimum extension (290 mm in total) that keeps every square at 15 degrees tilt or less on 57 mm squares with a 51 mm board border (the USCF maximum), a base-position error of +-10 mm and a board yaw of +-1 degree. 140/150 was chosen from the tied window pairs so both plates are almost the same length. The +125 mm and +150/+150 files are kept in `stl/candidates/` as alternatives; the +50 mm "Extended" links are superseded.
> **Print ONE link first** (the upper arm), check fit and sag, then the rest. The follower also needs a spring, a reprinted shoulder bracket with the spring strut, and a base plate: see "Shoulder spring, printed anchors, base plate and shopping list" below, and `VERIFY.md`. **Both plates fit only the Bambu X1C, diagonally; neither fits the Prusa MK3S+ (limit about 262 mm).**

Everything to print the long SO-101 at Supernode, Cory Hall. The 6-DoF parts stay in `upstream/` only.

**The short version.** The long follower differs from the stock SO-101 in exactly **two printed links** (upper arm and forearm) plus the **shoulder bracket with the spring strut**; the leader stays stock and is not printed. Print the fit gauges and one link first, then the rest, and reuse everything else from the current arm.
On the Bambu X1C at Supernode that is about 12 h 14 m and 340 g of PLA for the follower (354 g and 12 h 35 m with the fit gauges) (three prints of 3.5-5.5 h: upper arm, forearm and shoulder bracket with the spring strut; the links are too long to share a bed, and the 282 mm upper arm does not fit the MK3S+).

| Start here | |
| --- | --- |
| `PRINT_DAY.md` | one-page checklist: what to bring, print order, time, what to do if a print fails |
| `PARTS.md` | parts table: file, name, qty, new/replaced/reused, material, time, grams, needed or optional |
| `PRINT_SETTINGS.md` | exact settings, orientation, supports, servo-pocket fit test, warping |
| `SUPERNODE.md` | the printers (Bambu X1C, Prusa MK3S+), access, training, what is not stated |
| `BOM.md` | screws, servos (all 12 V, already owned), supplies, cables, torque margin, the "belts" claim (false), 6-DoF extras |
| `stl/split/`, `tools/split_spec.json` | **two-piece links** (pieces A, B and the splice plates for each link), assembled versions for the FE, the splice numbers |
| `LENGTHENING.md` | how the +140 / +150 mm links were made (mesh tool, validated against upstream) and how to change the length again |
| `LEADER.md` | **the leader stays stock** (user decision): what that means, links to `docs/LEADER_STOCK.md`, archive pointer for the unused long-leader work |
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
- **The leader stays stock** (user decision): no long links, no spring, stock clamping; joint angles map 1:1 (`docs/LEADER_STOCK.md`). Only the follower has the long links and the spring.
- **The links are 150 mm longer each**: much more torque on the shoulder and elbow (12 V servos on shoulder_lift and elbow_flex, a spring), cables about +300 mm, a new URDF (`src/robot/arms/make_arm.py --preset long`), a base plate, and **the shared pi0.5 checkpoint was trained on a stock arm** (see `ASSEMBLY.md`).
- **Nothing here has been test-printed.** Estimates and 3MFs come from OrcaSlicer 2.5.1; gauge-test before the real parts.
- **Supernode does not state** its filament, booking or unattended-print rules. Bring PLA and ask (`SUPERNODE.md`).

## Two-piece (spliced) links: for printers with a bed smaller than 282 mm

User: "remember there are 3d print bed limits!" The one-piece links sit on the X1C bed diagonally (12.5 / 16.8 mm to spare) and do not fit the MK3S+ at all, which ties the build to one printer and to long diagonal prints at the bed corners (warping, adhesion). So both long links (upper arm +140 mm, forearm +150 mm) also exist in two pieces, for the follower. **Splice design v2 (issue #67, after the structural FE): bearing-type, not friction-grip.**

| Piece | Plate (3MF) | X1C | MK3S+ |
| --- | --- | --- | --- |
| Upper arm A (elbow side) | `6_split_upper_A` | 2 h 36 m, 60 g | 6 h 12 m, 57 g |
| Upper arm B (shoulder side, ear, 6 perimeters) | `6_split_upper_B` | 3 h 20 m, 89 g | 8 h 03 m, 85 g |
| Upper arm: 4 splice plates (one print) | `6_split_upper_plates` | 1 h 13 m, 30 g | 2 h 34 m, 29 g |
| Forearm A (elbow end) flat | `6_split_forearm_A` | 2 h 06 m, 52 g | 5 h 05 m, 50 g |
| Forearm B | `6_split_forearm_B` | 1 h 53 m, 50 g | 4 h 39 m, 48 g |
| Forearm: 4 splice plates (one print) | `6_split_forearm_plates` | 0 h 53 m, 19 g | 1 h 54 m, 18 g |

Per link on the X1C: upper arm 7 h 09 m, 179 g (one-piece 5 h 19 m, 157 g with 6 perimeters); forearm 4 h 52 m, 121 g (one-piece 3 h 27 m, 103 g). MK3S+: upper arm 16 h 49 m, 171 g, forearm 11 h 38 m, 116 g. OrcaSlicer 2.5.1 estimates, 0.2 mm layers, 4 walls (6 for the pieces marked), tree supports, PLA; not measured. Piece sizes on the bed: upper arm A 140 x 52, B 158 x 70; forearm A 156 x 65, B 140 x 52 mm: each fits the MK3S+ straight with the 10 mm margin and a 180 x 180 bed.

**The splice** (all numbers in `tools/split_spec.json`; `tools/split_link.py`, `tools/build_split.py`):
- **Where:** a butt cut across the link, 124 mm (upper arm) and 140 mm (forearm) from the elbow end, in the constant-section span: away from the servo pockets, the elbow and wrist ends, and the spring ear (the ear is in piece B).
- **Key:** a printed tenon on piece A (**16 mm** long, 12 mm wide on the upper arm, 4 mm on the 10 mm-wide forearm rails, 8 mm high, 45-degree V underside so it prints without support) into a mortise in piece B with 0.15 mm clearance.
- **Fish plates:** four per link (one on each thickness face of each of the two rails), **116 mm** long (58 mm on each side of the cut, 2.4 x the 24 mm rail depth), 5 mm thick, inset flush into 5 mm pockets so the outer shape does not change; each plate is cut from the one-piece mesh, so the rail outline matches exactly (0.15 mm gap at both plate ends only).
- **Clamp bolts:** **8 x M3 x 20 mm socket cap screws and 8 M3 nyloc nuts per link**, four per rail at 22 and 38 mm each side of the cut (hole 3.4 mm; head counterbore 6.2 x 3 mm in the top plate; the nyloc nut in a 6.1 mm across-flats x 4.2 mm hex pocket in the rail core, ring side toward the bottom plate). They clamp the stack; they are **not** what carries the shear.
- **Shear in bearing, not by friction (structural finding: friction grip was only SF 1.1-1.3 at stall after PLA creep): 8 x 3 mm steel dowel pins per link, 4 per rail at 30 and 46 mm each side of the cut** (between the bolts), through plate, core and plate. The printed hole is 2.85 mm; after assembly **ream it to 3.0 mm through the whole stack** (a 3.0 mm drill bit turned by hand in a pin vise, so plate and core holes line up), then press the pin in (no slop; the pin bears on the PLA hole walls over 5 + 14 + 5 mm). Hand check: with the whole 2.94 N*m servo stall carried at the splice, the lever of the plates is about 29 mm, so each rail's plate takes about 51 N, i.e. about 25 N per dowel (two per side); bearing stress 25 N / (3 mm x 5 mm) = 1.7 MPa against about 17 MPa long-term for PLA with a 50% layer and creep knock-down: a safety factor of about 10 (my assumption; the structural agent redoes this in FE).
- **Washers:** none under the nuts: the nyloc nut seats in its hex pocket against the PLA core, which spreads the load better than a washer would, and the screw head sits in its counterbore. **Re-torque** (ASSEMBLY): snug the screws, then check and re-tighten after the first hour of load and after one week (PLA creeps; nyloc nuts hold, the dowels do not loosen).
- **Assembly of one link:** (1) nuts into the hex pockets from the bottom side; (2) bottom plates in their pockets; (3) turn over, tenon into mortise, top plates; (4) 8 screws from the top, firm; (5) **ream the 8 dowel holes to 3.0 mm through the stack, press the 8 pins in**; (6) check the plates sit flush and the link is straight against a ruler.
- **Layer direction and orientation:** as the one-piece links (flat on the bed, thickness up); the splice plates print flat with the counterbores up.
- **Same geometry:** the assembled link has the same joint centres as the one-piece STL, so `make_arm.py --preset long` (+140 / +150) stays valid. Overlay check (`tests/test_lengthen_link.py`, `tools/build_split.py`): every point of the one-piece surface lies within 0.006-0.009 mm on average of the assembled link; the worst deviation is 2.9 mm at the screw-head counterbores.
- **Not done:** the FE of this v2 splice (the structural agent has the geometry), a real printed test, any stiffness test: the one-piece link is stiffer than any spliced one.
- Renders (assembled and exploded, bed fit): `results/print_kit/feh/40_split_*.png`, `41_split_*.png`, `42_split_bed_fit.png`.

## Leader yokes (archived, NOT USED: the leader stays stock)

The structural FE (#53) found that a long leader's yokes fail at a 20 N hand force when printed flat (forearm elbow end layer SF 1.1; upper-arm shoulder end layer SF 0.63), and the fix was to print those yoke pieces standing on their cheek faces (layers parallel to the arm plane; the upright forearm piece passes at 20 N, the upright upper-arm piece was never FE-checked). Since **the leader stays stock** (user decision, 2026-11-18), those pieces are not printed: `stl/candidates/leader_long_not_used/` keeps the two upright STLs and their 3MFs with a `NOTE.md`. The bearing splice (dowel pins reamed to zero slop: structural FE PASS, dowel bearing SF at least 14.7, 0.17 mm at the TCP at stall; a 0.1 mm loose fit would be 1.9 mm) is unaffected: it is for the follower's two-piece links.

## Shoulder spring, printed anchors, base plate and shopping list

Everything for the spring and the base lives here (and is repeated where needed in `BOM.md`, `ASSEMBLY.md`, `PRINT_DAY.md`, `VERIFY.md`). All of it is a **first design, untested on hardware**: the spring spec and the anchor positions come from the 57 mm study (#31, PR #52, validated there in MuJoCo as a tendon); the printed anchors, the spring picks and the plate are ours.

### 1. The spring (spec from #31)

One extension spring for the follower, in the arm plane (shoulder_lift axis at the origin, r forward, z up, pan 0, lift 0).

| Quantity | Value |
| --- | --- |
| Rate | **0.306 N/mm** (1.75 lbf/in) |
| Hook-to-hook free length | **70 mm**, initial tension at most 2 N |
| Working length / force | 54 to about 143 mm, up to **24.2 N** (slack below 70 mm, which is fine: the arm is within about 30 degrees of vertical there) |
| At the hard stops of the lift range | 173 mm and 31.7 N, so rate the spring for **at least 40 N and 180 mm extended without set** (2.5 x free length). If one spring cannot, use two in series (0.61 N/mm and 35 mm free length each) |
| Base hook point | **110 mm behind and 40 mm above** the lift axis, on the pan-rotating shoulder bracket (not on the plywood) |
| Arm hook point | **58 mm along the upper arm and 25 mm behind its centreline** (the back face of the plate is 12.25 mm from the centreline, so the hook stands 13 mm clear) |
| Effect (arm agent) | peak static shoulder torque of the follower 2.23 to 1.09 N*m |

Length of the spring between the two hook points as the shoulder moves (our geometry, hooks at the points above): 54 mm at -45 deg (arm leaning back), 87 mm vertical, 120 mm at +30 deg, 148 mm at +60 deg. With the spec rate the force is 0 below 70 mm, 4.7 N vertical, 13.7 N at +30 deg, 21.6 N at +60 deg.

### 2. The printed anchors: nothing to bolt on

The anchors are printed into two parts that are rebuilt for the long arm anyway, so no screws, no holes, no drilling. **Both pins are regular octagons along y (the lift-axis direction), 6.0 mm across flats (6.49 mm across corners), with a root collar (11 mm across flats) and a 2.5 mm flange (12 mm across flats) that keep the hook in a 4.0 mm gap.** An octagon has no face steeper than 45 degrees in any of the four 90-degree print orientations, so the pins print without supports. *(Issue #104: the first design had 12 mm "diamond" pins; the 12 mm diagonal was wider than the hook of the 12 mm OD spring can close around, so they were replaced. Plot of the seated hook: `drawings/spring_hook_fit.png`.)*

![Hook seated on the new pin](drawings/spring_hook_fit.png)

| Part | What changed vs the stock/long part | Print |
| --- | --- | --- |
| `stl/springs/Rotation_Pitch_SO101_springpost.stl` (qty 2, one per arm; replaces the stock `Rotation_Pitch_SO101`) | a 14 x 22 mm strut from the rear flange of the shoulder bracket (clear of the pan-horn screw at x = 40) up and back to the base hook, octagonal pin (6.0 mm across flats) with its collar and flange pointing to -y | 3 h 28 m on the X1C, 80 g (including 15 g support); printed with the lift-axis direction up so the strut lies in the layers |
| `stl/long_arm/Upper_arm_SO101_plus140_spring.stl` (qty 2; the long upper arm with the ear) | an ear (6 mm thick) on the back face of the -y rail at 58 mm from the lift axis carrying the arm pin | 5 h 19 m on the X1C, 157 g (including 12 g support); the ear grows upward from the back face, with a little tree support |

Where the hooks ride: the spring plane is **y = -18.3 mm** (the middle of the -y rail, exactly the plane the arm agent validated), so the pins sit inside the arm's own width and the arm still prints diagonally on the bed. The hook gap is y = -16.0 to -20.0 mm (collar face to flange), so the hook centre (y = -18.3) sits 2.3 mm from the collar and the hook cannot slide more than 0.8 mm either way.
**Pin strength** (hand calculation, `tools/spring_hook_fit.py`; the pin is a cantilever on its collar, bending stress sigma = Kt F lever c / I with I = 70.9 mm^4, c = 3.25 mm, stress-concentration Kt = 2 at the collar, lever 2.3 mm with the hook mid-gap, 2.8 mm with the hook jammed against the flange). The pins print standing up (lift axis up), so the pin bends across the layers: PLA is taken at 20 MPa across layers (short term), 45 MPa along them, 8 MPa across layers under sustained load. 

| load | sigma (Kt = 2) | safety factor across layers (20) | sustained (8) |
| --- | --- | --- | --- |
| arm vertical, 5 N held all day | 1.0 MPa | 19 | 7.6 |
| working maximum 26 N | 5.5 MPa | 3.7 | 1.5 |
| 31.7 N at the lift stops | 6.7 MPa | 3.0 | 1.2 |
| spring cap 40 N, hook jammed on the flange | 10.3 MPa | 2.0 | 0.8 |

The sustained column only matters for the first row (the arm is parked leaning back, where the spring is slack, so the permanent load is about 0 N; the peak loads last seconds). Safety factors along the layers (45 MPa) are 4.4 or more in every row. The earlier 12 mm pin was stiffer (the CalculiX run in `docs/STRUCTURAL_VERIFICATION.md` found 2.7 MPa at 27 N), but it could not take the hook. **The new pin is checked by hand only: the structural agent should re-run the post and ear FE with the 6 mm pin (issue #53).** If a pin cracks at the collar, the cheap fixes are a 3 mm steel dowel through the pin into the boss (the splice dowels of the BOM; the hole is not designed in this version) or printing the post with 6 perimeters. The strut (14 x 22 mm over 108 mm, about 15 MPa at 100 N) and the arm ear (6 x 18 mm, about 6 MPa at 100 N) are unchanged. Use PLA with 4 walls, or PETG for the shoulder bracket if it will sit next to a hot servo.

**Hooking the spring:** the listed spring has open C-hooks. Spring the open end of the hook over the pin (a 2.5 mm wider gap, with needle-nose pliers if needed), seat the hook in the gap between the collar and the flange, and close the hook again. The flange (12 mm across flats) is wider than the hook, so it cannot slide off. **Hook-fit tolerance:** the listing does not state the hook's inner diameter; its photos show hooks of 10-11.5 mm outer diameter, i.e. about 8-9.3 mm inner. The pin (6.49 mm across corners) leaves 1.0 mm radial clearance at an 8.5 mm hook and 0.5 mm at 7.5 mm, the smallest accepted. **Check on arrival:** a 7.0 mm drill bit (or the shank of any 7 mm bit) must pass through the hook loop; if it does not, do not use that spring.

Clearance (arm agent, MuJoCo, base hook point against the arm geometry over the arm shapes; worst pose is the upper arm leaning back with the forearm folded): at shoulder_lift -65 deg **-2.8 mm (collision)**, -60 deg 7.4 mm, -57 deg 13.4 mm, -55 deg 17.3 mm, -50 deg 27 mm, -40 deg 46 mm, 0 deg 97 mm, +60 deg 90 mm. The lowest lift the 57 mm board needs is about -57.3 deg (the nearest squares); READY is -39 deg. The arm agent's clearance figures were computed for the 12 mm diamond pin; the pin is now smaller (6.49 mm across corners, flange 13 mm across corners instead of 18 mm), so the real clearance is larger, but the hook (about 10-11.5 mm outside diameter) now sits at the same place: re-run `tools/check_anchor_clearance.py` on the new meshes before trusting the numbers. **shoulder_lift must be limited in software to at least -57 deg on the follower and in the leader mapping** (do not tighten it: the nearest squares would be lost). My own mesh-distance check is `tools/check_anchor_clearance.py` (low-poly, non-watertight meshes: surface distances only; the arm agent's data is the reference, `results/arm_long/spring_clearance.json` in PR #52).

### 3. Choosing and testing the spring

**The spring (one part, verified 2026-11-18):** CREEYA "22pcs Extension Springs Assortment Kit, Length 5cm 6cm 7cm 8cm 9cm 10cm 11cm 12cm, Wire Diameter 1.2mm, Outside Diameter 12mm", **https://www.amazon.com/dp/B0D1N3DKYJ** (ASIN B0D1N3DKYJ, US$9.92 at the time of checking, the link resolves to this listing; the older `/clp/B0D1N3DKYJ` form is the same product). What the listing states: 304 stainless steel; sizes 1.2 x 12 x 50 / 60 / **70** / 80 / 90 / 100 / 110 / 120 mm ("wire diameter x outer diameter x overall length"), 4 pieces each of 50, 60 and 70 mm and 2 pieces of the others; "with hook". **Use the 1.2 x 12 x 70 mm spring** (overall length = outside of one hook to the outside of the other; the inside-to-inside free length is about 70 - 2 x 1.2 = 67.6 mm). It states no spring rate, initial tension, maximum load or hook inner diameter. Its product photos show open C-hooks bent from the end coil, about 10-11.5 mm outside diameter. I searched Amazon for a listing that states a rate and a free length and found none (the listings give wire, OD and length only), so **the spring must be measured**.

**Rate estimate from the wire formula** k = G d^4 / (8 D^3 N), wire d = 1.2 mm, mean coil diameter D = 12 - 1.2 = 10.8 mm, about 43 active coils (a 52 mm coil body at 1.2 mm per coil: 70 mm overall less two hooks of about 9 mm), G = 69-77 GPa for 304 wire: **k = 0.33 to 0.37 N/mm**, against the 0.30 N/mm spec (the arm study's 0.38 N/mm for the 70 mm spring used G = 79 GPa). **Where the spring starts to pull:** the hooks bear on the pin faces (about 3.1 mm from each pin centre), so the pull begins when the pin centres are 67.6 + 2 x 3.1 = about 73.8 mm apart. The MuJoCo model (`L0 = 70 mm` centre to centre, rate 0.302 N/mm) starts 3.8 mm earlier, which is 1.2 N more force at the far reach; the higher real rate (0.33-0.37) more than makes up for it. Do not rely on either number: measure.

*Rejected second source:* the XINHUI 1.5 x 15 x 70 mm spring (https://www.amazon.com/dp/B09VPQVGN5, 2 pcs, US$19.12; listing: spring steel, wire 1.5 mm, OD 15 mm, lengths 40-100 mm, "open hook design") has the same kind of hook but, by the same formula, a rate of about 0.6 N/mm (46 mm body, about 31 coils): it would pull about 60 N at the lift stops, above the pin and the 40 N rating, so it is not used.

**The free length matters as much as the rate** (arm agent, re-simulated with those numbers; peak shoulder torque without a spring is 2.23 N*m):

| rate / free length | peak shoulder torque | cancellation | max force |
| --- | --- | --- | --- |
| 0.30 N/mm at 70 mm | 1.13 N*m | 41% | 25.7 N |
| **0.38 N/mm at 70 mm** | **0.84 N*m** | **52%** | 32.4 N |
| 0.31 N/mm at 80 mm | 1.23 | 32% | 23.3 N |
| 0.27 N/mm at 90 mm | 1.48 | 20% | 17.6 N |
| 0.24 N/mm at 100 mm | 1.66 | 12% | 13.3 N |

A longer free length makes the spring go slack where the arm is near vertical. **Use a spring whose measured rate is at least 0.30 N/mm** and keep the working force at or below 25 N; the 70 mm spring of the pack (estimated 0.33-0.37 N/mm) is the one to use. If you must use a spring with a longer free length, **take up the excess with a non-stretch cord on the arm pin: cord length = measured free length minus 70 mm** (loop the cord on the arm pin and hook the spring to the cord).

**If the measured rate is not what the formula says** (use the table above: peak shoulder torque is about 1.13 - 3.6 x (k - 0.30) N*m, stall 2.94 N*m; the arm agent re-checks it): **0.28-0.42 N/mm: use it as it is** (peak torque 1.2 to 0.7 N*m; at 0.42 N/mm the pull at the lift stops is (173.3 - 73.8) x 0.42 = 42 N, just above the 40 N rating, so keep the lift software limits). **0.24-0.28 N/mm:** still safe for the servo (about 1.4 N*m peak, safety factor 2.1 on stall) but cancels less; consider the 60 mm spring of the same box (fewer coils, stiffer, about 0.41 N/mm by the formula, then re-measure). **Below 0.24 or above 0.42 N/mm:** do not use it; pick another length from the same box (80 mm is about 0.27 N/mm, 60 mm about 0.41; take up excess free length with the cord below) and re-measure. Tell the arm agent the measured rate, free length and initial tension.

Hang-weight test (5 minutes, a 1 kg bag of sugar and a ruler):
1. Measure the free length (hook to hook, outside to outside is fine) with no load.
2. Hang 1 kg (9.81 N). The extension for 0.30-0.38 N/mm should be about **26 to 32 mm** (rate = (9.81 - initial tension) / extension). Rate below 0.30 N/mm (extension over about 33 mm) is too soft.
3. Stretch it by hand to 180 mm and release: it must return to within 1 mm of its free length (no set). If it does not, discard it.
4. Send the measured rate, free length and initial tension to the arm agent (it re-checks the torque curve).

### 4. Base: the plate must be held down at its four corners

**Plywood or MDF, 250 x 250 x 12 mm, about 0.7 kg, cut by hand (not printed): drawing `drawings/base_plate.png` (SVG next to it).** Final spec from the stability study (structural agent, PR #66, `docs/ANTI_TIP.md` there; it has the **luggage-scale test checklist**, link it from your build notes), for the final +140/+150 arm:

- **Plate:** 250 x 250 x 12 mm ply, **pan axis 45 mm from the front edge**, centred left to right. Hold-down holes **O5.5 mm, 20 mm in from each edge** (one in each corner, countersunk). With the recommended gap the front edge is 55 mm from the playing area (board borders up to 40 mm) or 68 mm (51 mm border).
- The plate is held down at its four corners (20 mm in) **only to a bench top that is itself fixed and solid (a real workbench, not a loose board or a desk that can slide)**: a loose board is a free sheet and tips (safety factor 0.09-1.17).
- **Fastener (each corner, capacity >= 1 kN): an M4 bolt from above with an O12 washer, through the plate and the bench top, with a washer and nut underneath; or an M4 T-nut with its FLANGE ON THE UNDERSIDE of the bench board** (bolt tension then pulls the flange into the wood). Alternative (about 450 N, assumed): #10 x 50 mm screws with at least 30 mm of thread in a solid bench top. **Never put a T-nut flange on the top face (only 150-350 N) and never use #8 x 45 screws.** Rear or front clamps alone are not allowed on the fixed-bench plate: the lever from the rear tipping edge is 20 mm and they would need 600-3000 N.
- **Portable variant (desk): one 18 mm ply sheet, 720 mm deep x 800 mm wide, with 4 screw C-clamps at the front AND rear desk edge, each tightened to >= 200 N (cork or rubber pads; check on a bathroom scale), or 4 printed under-edge hooks as positive stops. Keep the pan axis at least 90 mm from the sheet's REAR edge** so the 61 mm base footprint and the 80 mm strut sweep are on the sheet. The camera pole gets its own desk clamp, or sits on the sheet with the sheet 850 mm deep.
- **Why:**** the arm's wrench lifts the plate about its rear edge (the gripper pressing on the board) and tips it about the front edge (arm hanging out); the plate weighs only about 4.4 N, so every restoring moment comes from the hold-downs.
- **Required pull per fastener** (safety factor 2 operating, 1.5 faults): 6 N operating (e7-e5 and AlphaZero), <= 112 N blocked TCP, <= 150 N collision stall, 102 N human 30 N push (follower, working set with the TCP at most 250 mm out; rule: no TCP above 250 mm outside transit); shear at most 50 N per fastener.
- **The leader stays stock, so its cases (110 N leader hand 30 N, 269 N leader yank 90 N peak, and the leader half of the rule that plain #8 screws fail) do not apply to this plate**: the largest remaining requirement for the follower's plate is the 150 N collision stall (112 N blocked TCP, 102 N human 30 N). The red-team follow-up of the stability study (PR #66) re-issued the follower-only spec above (underside T-nut flange or through-bolt, solid bench, no #8 screws).
- **Portable variant (no screws):** one 18 mm ply sheet, **700 x 800 mm per robot or 800 x 800 mm for two robots facing**, the board against 6 mm cleats, **4 screw C-clamps (jaw at least 100 mm, throat at least 50 mm) on the front AND the rear desk edge**, pads at y = +-250 mm: at most 106-123 N per clamp. No printed part is required (an optional edge hook of at most 120 x 60 mm would fit the bed).
- **These capacities and loads are the structural agent's assumptions** (fastener withdrawal, clamp force): run its luggage-scale test before trusting the arm to them.
- **Pan axis distance:** 100 mm from the nearest board edge (structural agent: all 128 grasp/carry poses at 15 degrees or less, shoulder torque of one sign, lowest lift -49.5 degrees; 70 mm needs -66.5 degrees).
- **Spring strut sweep (checked here on the real STL):** the strut and pin reach at most **94.9 mm** from the pan axis (the pin tip corner at y = -34 mm), a little more than the 79.6 mm of the hook point alone. The nearest corner screw is **108 mm** from the pan axis (the front screws are 25 mm ahead of it and 105 mm to each side), so a washer of O12 (radius 6 mm) leaves about 7 mm: clear, but only just, and a spring hook wrapped on the pin adds a few millimetres. Keep the washers at O12 and put nothing else inside the 95 mm circle.
- **Plate tilt under the screws:** at most 0.06 degrees (about 0.7 mm TCP error).
- The base has no bolt holes in the STL; it has two slots about 9 x 17.5 mm. Fasten the base to the plate by setting the printed base on it, marking through the slots, drilling, and bolting with 2 x M5 x 30 mm bolts and washers into M5 T-nuts (flange under the plate), at least 20 mm clear of the plate's rear edge. **The slot positions are not yet verified** (a registration of the STL against the arm model was too loose to read them): the stability agent asked for the real positions and, if the slots give less than a 100 mm lever, a 4-bolt base adapter (target SF 2 including the printed base; requirement: 4 bolts at the footprint corners, x +-35, y +-47 mm, take <= 158 N pull and <= 57 N shear each, against <= 300 N pull and <= 144 N shear per bolt for the two M5 behind the pan axis). Not designed yet: measure the slots on the real part first. **Update (hardware agent, PR #119): do not rely on the base's slots.** The stock `Base_SO101` slots (5 x 8.7 mm diamonds in the STL) look like lightening vents, not mounting slots, and their positions were never measured on the real part (our STL registration was 6.8 mm loose). Use the printed **base capture frame** instead (`stl/base_frame/Base_capture_frame.stl`, `tools/build_base_frame.py`): it wraps the base flange with 0.3 mm clearance, presses it down with lips, and bolts to the plate through four M5 lugs outside the base outline; no measured slot needed.

### 5. Shopping list (plain Amazon product URLs, no affiliate tags; availability and prices not checked)

| Item | Qty | Link | Notes |
| --- | --- | --- | --- |
| **Extension spring assortment, CREEYA, 22 pcs: wire 1.2 mm, OD 12 mm, 304 stainless, overall lengths 50-120 mm (use the 70 mm size; 4 of them in the box)** | 1 | https://www.amazon.com/dp/B0D1N3DKYJ | the one spring of the design; the listing states wire, OD and lengths only, no rate or hook ID: measure rate (hang-weight test above) and check the hook (a 7.0 mm drill bit must pass through it). Only the follower is sprung (one spring); the box gives four 70 mm springs. Verified 2026-11-18 |
| 12 V 5 A DC supply, UL listed, 5.5 x 2.1 mm | 2 (one per arm) | https://www.amazon.com/12V-5A-Universal-100-240V-Converter/dp/B0C464B3MH and https://www.amazon.com/100-240V-Supply-Adapter-Switching-5-5x2-1mm/dp/B014W2ZC68 | check centre positive and 12 V with a meter |
| Baltic birch plywood, 12 mm, 12 x 12 in (305 mm), custom sizes available | 1 | https://www.amazon.com/12mm-Baltic-Birch-Plywood-Sheets/dp/B07NQQNS7B | cut to 250 x 250; or MDF/plywood from a hardware store |
| **M4 nuts and washers, or M4 T-nuts (flange on the UNDERSIDE), 4 per robot; plus M5 T-nuts, 2 per robot** | 1 kit | M4 nuts: hardware store; T-nut/insert assortment: https://www.amazon.com/Threaded-Inserts-Assortment-Hardwoods-Furniture/dp/B0DSJ9KJ34 | through-bolt with a nut under the bench top, or a T-nut flange under the board (>= 1 kN); the M5 T-nuts (flange under the plate) take the M5 x 30 base bolts |
| **M4 x 40 bolts and O12 washers, 4 each per robot** | 1 | hardware store (the M5 stainless kit below has no M4) | one bolt and one O12 washer per corner of the plate (through-bolt: add a washer and nut below) |
| #10 x 50 mm screws, at least 30 mm thread in a solid bench top (alternative to the M4 set, about 450 N, assumed) | 4 per robot | hardware store | **not** #8 x 45 screws |
| M5 x 30 bolts (instead of M5 x 20) for the base-to-plate joint | 2 | the M5 stainless kit below | with the M5 T-nuts, washers |
| 4 screw C-clamps with cork/rubber pads, one 18 mm ply sheet 720 x 800 mm (portable variant only) | 4 + 1 | hardware store | tighten each to >= 200 N |
| Bench board to screw into: 18 mm plywood or the desk top | 1 | hardware store | a sacrificial board; the inserts or screws need the full 18 mm |
| Portable variant: 18 mm plywood sheet 700 x 800 mm (800 x 800 mm for two robots), 6 mm cleats, 4 screw C-clamps (jaw at least 100 mm, throat at least 50 mm) | 1 sheet + 4 clamps | https://www.amazon.com/clp/B07ZWF1RQR (4 inch C-clamps) | front AND rear desk edge, at most 106-123 N each |
| 4 inch C-clamps (fallback only, desk edges) | optional | https://www.amazon.com/clp/B07ZWF1RQR | cannot give the corner lever |
| M5 stainless bolts with nuts and washers (M5 x 30) | 1 kit | https://www.amazon.com/Screws-Assortment-Stainless-Washers-Combination/dp/B0F3XV8NYZ | for the base plate; anchors need no screws |
| 3-pin servo cables, about 300 mm longer than stock | 3 per arm | **no confirmed Amazon listing**: STS3215 uses a 3-pin 2.54 mm Molex 5264-style connector (pin 1 GND, pin 2 VCC, pin 3 signal per one listing's servo sheet); generic RC "JR" extensions will not fit | buy from the servo seller, or crimp pre-crimped 22 AWG KK 254 / 5264 cable: https://www.amazon.com/Keszoox-Connector-Assortment-Compatible-Pre-Crimped/dp/B0DCYYWZT7 (check the cable length and housing before buying) |
| 12 V STS3215 servos (already owned) | - | for reference: https://www.amazon.com/DIYmall-STS3215-Magnetic-Encoder-Robotic/dp/B0FGNTDV3Y | not needed |

The links come from search results and were not opened in a browser by us; check each page's size, rating and material before ordering.

## Final assembly step: calibrate and teleoperate (read before the first teleop)

The follower is the long arm, LeRobot id **`so101_long_follower`**. After the last screw: calibrate it (`lerobot-calibrate --robot.type=so101_follower --robot.id=so101_long_follower ...`, sweeping **shoulder_lift only down to the spring post**), calibrate the stock leader (`--teleop.id=leader`), then teleoperate or record ONLY with `src/robot/arms/leader_stock/teleop_long.py` / `record_long.py`
(`--dry-run`, then `--check-only`, then live with `--i-am-at-the-robot`). **Never `lerobot-teleoperate` or `lerobot-record` with the long arm**: they drive its shoulder about 21 degrees off. Steps and reasons: [`docs/LEADER_STOCK.md`](../../docs/LEADER_STOCK.md), "Teleop and calibration steps".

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
