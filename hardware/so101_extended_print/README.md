# Print kit: the long SO-101 for the chess robot (issue #32)

> **NOT READY TO PRINT THE FINAL KIT (2026-11-21).** Open problems are tracked in **#138**: the PLA recompute (#136: masses, FE, creep, heat, spring), anti-tip with margins and the real hold-down test (#61, T11), the measured spring rate, the real board (#5), the structural follow-ups (#71) and the long arm's elbow margin (#141). A **PROTOTYPE print** is allowed to find the expected failure points early: plan, order and stop rules in **#140** and `PRINT_DAY.md`. Nothing here is "final" until #138's evidence table is closed.
>
> **Decisions (user, 2026-11-20): printer = Bambu Lab X1 Carbon, material = PLA only** (ASA dropped; `MATERIALS.md` keeps the ASA study as history). **Follower only**: the leader stays stock (`docs/LEADER_STOCK.md`; the leader-specific pieces are in `stl/candidates/leader_long_not_used/`). **One-piece links on the X1C are the default**; the two-piece links (`stl/split/`) and the MK3S+ files are **UNUSED** (kept in the repo, see "Two-piece links" below).
>
> **Arm size (57 mm study, #31 / PR #52):** upper arm stock +140 mm (plate 282.2 mm), forearm stock +150 mm (plate 280.7 mm), one arm, the same 6 joints. Why: the minimum extension (290 mm in total) that keeps every square at 15 degrees tilt or less on 57 mm squares with a 51 mm board border (the USCF maximum), a base-position error of +-10 mm and a board yaw of +-1 degree. The +125 mm and +150/+150 files are alternatives in `stl/candidates/`. This assumed the 57 mm / 25 mm-border board and is unconfirmed against the real board (#5).
>
> **Print order: the FOREARM first** (the warp test, 4 h 38 m), then the upper arm (check fit, sag, the spring ear), then the shoulder bracket and the rest (`PRINT_DAY.md`). **Both long plates fit only the Bambu X1C, diagonally; neither fits the Prusa MK3S+.** The follower also needs a spring, the reprinted shoulder bracket with the spring strut, and the base hold-down (two C-clamps on the base's rear side ears with two printed shoes: "Base" below and `docs/ANTI_TIP.md`).


Everything to print the long SO-101 at Supernode, Cory Hall. The 6-DoF parts stay in `upstream/` only.

**The short version.** The long follower differs from the stock SO-101 in exactly **two printed links** (upper arm and forearm) plus the **shoulder bracket with the spring strut**; the leader stays stock and is not printed. Print the fit gauges and the forearm first, then the rest, and reuse everything else from the current arm.
On the Bambu X1C at Supernode that is about 12 h 14 m and 340 g of PLA for the follower (354 g and 12 h 35 m with the fit gauges) (three prints of 3.5-5.5 h: upper arm, forearm and shoulder bracket with the spring strut; the links are too long to share a bed, and the 282 mm upper arm does not fit the MK3S+).

| Start here | |
| --- | --- |
| `PRINT_DAY.md` | one-page checklist: what to bring, print order, time, what to do if a print fails |
| `PARTS.md` | parts table: file, name, qty, new/replaced/reused, material, time, grams, needed or optional |
| `PRINT_SETTINGS.md` | exact settings, orientation, supports, servo-pocket fit test, warping |
| `SUPERNODE.md` | the printers (Bambu X1C, Prusa MK3S+), access, training, what is not stated |
| `BOM.md` | screws, servos (all 12 V, already owned), supplies, cables, torque margin, the "belts" claim (false), 6-DoF extras |
| `stl/split/`, `tools/split_spec.json` | **UNUSED two-piece links** (pieces A, B and the splice plates for each link), assembled versions for the FE, the splice numbers |
| `LENGTHENING.md` | how the +140 / +150 mm links were made (mesh tool, validated against upstream) and how to change the length again |
| `LEADER.md` | **the leader stays stock** (user decision): what that means, links to `docs/LEADER_STOCK.md`, archive pointer for the unused long-leader work |
| `VERIFY.md` | **"double check everything will work"**: scripted checks, bed fit, fasteners, cables, power, spring, order of operations |
| `drawings/` | base plate drawing (PNG and SVG) |
| `ASSEMBLY.md` | order of operations, differences from stock, calibration, software, checklist |
| `SOURCES.md` | upstream licences, commits, what we derived, **why there is no CAD** |
| `stl/` | the files to print (oriented, on the bed): `long_arm/` (the long-arm links), `optional/`, `stock_oriented/`, `candidates/` and `superseded_extended_50mm/` (not for printing) |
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
- **The links are 150 mm longer each**: much more torque on the shoulder and elbow (12 V servos on shoulder_lift and elbow_flex, a spring), cables longer (see the [cable length rule](BOM.md#cable-length-rule)), a new URDF (`src/robot/arms/make_arm.py --preset long`), a base plate, and **the shared pi0.5 checkpoint was trained on a stock arm** (see `ASSEMBLY.md`).
- **Nothing here has been test-printed.** Estimates and 3MFs come from OrcaSlicer 2.5.1; gauge-test before the real parts.
- **Supernode does not state** its filament, booking or unattended-print rules. Bring PLA and ask (`SUPERNODE.md`).

## Two-piece (spliced) links: UNUSED (the X1C one-piece links are the default)

> **UNUSED since 2026-11-20 (X1C chosen, one-piece links are stiffer): nothing in this section is on the print list.** Kept for the case that the X1C is unavailable; the splice FE, the hardware and the re-torque steps were never finished (#67).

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
| Rate | **0.306 N/mm** (1.75 lbf/in) spec. **Measured 2026-12-02 (user, hang test of the bought CREEYA 1.2 x 12 x 70): 0.335 N/mm (0.32-0.35 from the +-1 mm readings), inside the 0.28-0.42 "use it as it is" band** |
| Hook-to-hook free length | **70 mm**, initial tension at most 2 N spec. **Measured: 70 mm outside to outside (pull starts at 73.8 mm pin-centre distance), initial tension 3.1 N (2.8-3.4): ABOVE the 2 N spec, and the force law is F = 0 below 73.8 mm, then 3.1 N + 0.335 N/mm x (L - 73.8 mm)** |
| Working length / force | 54 to about 143 mm, up to **24.2 N** (slack below 70 mm, which is fine: the arm is within about 30 degrees of vertical there) |
| At the hard stops of the lift range | 173 mm and 31.7 N, so rate the spring for **at least 40 N and 180 mm extended without set** (2.5 x free length). If one spring cannot, use two in series (0.61 N/mm and 35 mm free length each) |
| Base hook point | **110 mm behind and 40 mm above** the lift axis, on the pan-rotating shoulder bracket (not on the plywood) |
| Arm hook point | **58 mm along the upper arm and 25 mm behind its centreline** (the back face of the plate is 12.25 mm from the centreline, so the hook stands 13 mm clear) |
| Effect (arm agent) | peak static shoulder torque of the follower 2.23 to 1.09 N*m |

Length of the spring between the two hook points as the shoulder moves (our geometry, hooks at the points above): 54 mm at -45 deg (arm leaning back), 87 mm vertical, 120 mm at +30 deg, 148 mm at +60 deg. With the spec rate the force is 0 below 70 mm, 4.7 N vertical, 13.7 N at +30 deg, 21.6 N at +60 deg.

### 2. The printed anchors with STEEL pins (2026-11-21, #136)

The anchors are printed into the shoulder bracket and the upper arm. **The printed octagon pins FAILED the creep target** at the permanent 9-10.5 N of the rest pose (SF 2.8 at 23 C, 1.6 at 45 C, target 3), so each anchor now keeps only its printed **boss** (the 11 mm across-flats collar on the 22 mm tip block / the 6 mm ear) and has a **5.3 mm through-hole along y for an M5 steel bolt**: **ISO 7380 button-head screws, M5 x 40 at the shoulder bracket and M5 x 25 at the upper arm, head on the OUTER side**, two DIN 9021 washers (OD 15) each, a thin M5 nut on the inner face and thread locker. The hook rides on the 5 mm shank between the collar (y = -16) and the outer washer (y = -20.6). Bearing check of the boss (`tools/spring_pin_check.py`): bearing 1.1-1.4 MPa at the permanent 10.5 N (SF 4.3 at 23 C and 2.5 at 45 C for the arm ear with the conservative across-layer strength; base boss 5.5 / 3.1), 2.9-3.7 MPa at the 27.5 N working peak (SF 2.6-3.3 with an hours-long creep factor): **marginal under the conservative criterion for the arm ear, not a verified pass**; the steel itself has SF > 85. Bearing is compression (PLA is stronger in compression than the 17.5 MPa across-layer value used); T5 (24 h at the hard stop, reference line) is the measurement. *(Earlier printed design, issue #104: regular octagons, 6.0 mm across flats, a collar and a 2.5 mm flange; STL history in git.)*

![Hook seated on the OLD printed pin (history; the bolt is 5 mm round, hook ID 9.6 mm)](drawings/spring_hook_fit.png)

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

**CORRECTED 2026-11-21 (#136): the earlier sentence here ("the arm is parked leaning back, where the spring is slack, so the permanent load is about 0 N") is FALSE for the planned rest pose.** The spring is slack only near READY (shoulder_lift about -39 deg) and below -57 deg; at the centred rest pose q = [-110, 14, 87, -83] deg the spring carries **about 9.4-10.5 N (k 0.33-0.37 N/mm) permanently, for as long as the arm is parked**, and 4-5 N at shoulder_lift 0. So the sustained column matters for the rest pose too: at 10.5 N the pin stress is 2.2 MPa and the creep-adjusted safety factor across layers is **2.8 at 23 C and 1.6 at 45 C against the target 3 (FAIL at 45 C, marginal at room temperature)**; the working-maximum rows (26-31 N) last minutes to hours per session. Mitigations (open, #136): park with the spring slack (READY side) or unhook the spring for storage; a steel dowel through the pin; print the pin along the layers. The first-row reading below ("5 N held all day") is therefore not the parked load; use the 10.5 N row of `docs/PLA_ANALYSIS.md`. Safety factors along the layers (45 MPa) are 4.4 or more in every row. The earlier 12 mm pin was stiffer (the CalculiX run in `docs/STRUCTURAL_VERIFICATION.md` found 2.7 MPa at 27 N), but it could not take the hook. **The new pin is checked by hand only: the structural agent should re-run the post and ear FE with the 6 mm pin (issue #53).** If a pin cracks at the collar, the cheap fixes are a 3 mm steel dowel through the pin into the boss (the splice dowels of the BOM; the hole is not designed in this version) or printing the post with 6 perimeters. The strut (14 x 22 mm over 108 mm, about 15 MPa at 100 N) and the arm ear (6 x 18 mm, about 6 MPa at 100 N) are unchanged. Use PLA with 4 walls, or PETG for the shoulder bracket if it will sit next to a hot servo.

**Hooking the spring:** the listed spring has open C-hooks. Spring the open end of the hook over the pin (a 2.5 mm wider gap, with needle-nose pliers if needed), seat the hook in the gap between the collar and the flange, and close the hook again. The flange (12 mm across flats) is wider than the hook, so it cannot slide off. **Hook-fit tolerance:** the listing does not state the hook's inner diameter; its photos show hooks of 10-11.5 mm outer diameter, i.e. about 8-9.3 mm inner. The pin (6.49 mm across corners) leaves 1.0 mm radial clearance at an 8.5 mm hook and 0.5 mm at 7.5 mm, the smallest accepted. **Check on arrival:** a 7.0 mm drill bit (or the shank of any 7 mm bit) must pass through the hook loop; if it does not, do not use that spring.

Clearance (arm agent, MuJoCo, base hook point against the arm geometry over the arm shapes; worst pose is the upper arm leaning back with the forearm folded): at shoulder_lift -65 deg **-2.8 mm (collision)**, -60 deg 7.4 mm, -57 deg 13.4 mm, -55 deg 17.3 mm, -50 deg 27 mm, -40 deg 46 mm, 0 deg 97 mm, +60 deg 90 mm. The lowest lift the 57 mm board needs is about -57.3 deg (the nearest squares); READY is -39 deg. The arm agent's clearance figures were computed for the 12 mm diamond pin; the pin is now smaller (6.49 mm across corners, flange 13 mm across corners instead of 18 mm), so the real clearance is larger, but the hook (about 10-11.5 mm outside diameter) now sits at the same place: re-run `tools/check_anchor_clearance.py` on the new meshes before trusting the numbers. **shoulder_lift must be limited in software to at least -57 deg on the follower and in the leader mapping** (do not tighten it: the nearest squares would be lost). My own mesh-distance check is `tools/check_anchor_clearance.py` (low-poly, non-watertight meshes: surface distances only; the arm agent's data is the reference, `results/arm_long/spring_clearance.json` in PR #52).

### 3. Choosing and testing the spring

**The spring (one part, verified 2026-11-18):** CREEYA "22pcs Extension Springs Assortment Kit, Length 5cm 6cm 7cm 8cm 9cm 10cm 11cm 12cm, Wire Diameter 1.2mm, Outside Diameter 12mm", **https://www.amazon.com/dp/B0D1N3DKYJ** (ASIN B0D1N3DKYJ, US$9.92 at the time of checking, the link resolves to this listing; the older `/clp/B0D1N3DKYJ` form is the same product). What the listing states: 304 stainless steel; sizes 1.2 x 12 x 50 / 60 / **70** / 80 / 90 / 100 / 110 / 120 mm ("wire diameter x outer diameter x overall length"), 4 pieces each of 50, 60 and 70 mm and 2 pieces of the others; "with hook". **Use the 1.2 x 12 x 70 mm spring** (overall length = outside of one hook to the outside of the other; the inside-to-inside free length is about 70 - 2 x 1.2 = 67.6 mm). It states no spring rate, initial tension, maximum load or hook inner diameter. Its product photos show open C-hooks bent from the end coil, about 10-11.5 mm outside diameter. I searched Amazon for a listing that states a rate and a free length and found none (the listings give wire, OD and length only), so **the spring must be measured**.

**Rate estimate from the wire formula** k = G d^4 / (8 D^3 N), wire d = 1.2 mm, mean coil diameter D = 12 - 1.2 = 10.8 mm, about 43 active coils (a 52 mm coil body at 1.2 mm per coil: 70 mm overall less two hooks of about 9 mm), G = 69-77 GPa for 304 wire: **k = 0.33 to 0.37 N/mm**, against the 0.30 N/mm spec (the arm study's 0.38 N/mm for the 70 mm spring used G = 79 GPa). **Where the spring starts to pull:** the hooks bear on the pin faces (about 3.1 mm from each pin centre), so the pull begins when the pin centres are 67.6 + 2 x 3.1 = about 73.8 mm apart. The MuJoCo model (`L0 = 70 mm` centre to centre, rate 0.302 N/mm) starts 3.8 mm earlier, which is 1.2 N more force at the far reach; the higher real rate (0.33-0.37) more than makes up for it. Do not rely on either number: measure. **Measured 2026-12-02 (user): rate 0.335 N/mm, initial tension 3.1 N, empty length 70 mm hook to hook outside to outside (so the pull starts at 73.8 mm as above); 0 g 0 mm, 454 g 4 mm, 1.239 kg 27 mm; stretched by hand to 180 mm (about 40 N) it returned to its original length.** The sim now uses exactly this law (`ik_chess/ik_chess/spring_law.py`). Consequences (old = 0.302 N/mm, 70 mm, no initial tension; PR for cb-5chz): the spring pulls 2.4-5.2 N more over lifts 0 to +100 deg, 27.1 N at lift +57 deg (above the 26 N working cap above), 31.8 N at the +75 deg planning limit and 36.4 N at the +100 deg stop (40 N rating: 3.6 N margin, 38.2 N at the top of the measured band); the peak static shoulder torque over the 128 board poses falls from 1.15 to 0.93 N*m; the worst backward torque stays about 1.1 N*m upright. Boss bearing (`tools/spring_pin_check.py`): at the working peak the arm ear SF is 2.2 and the base boss 2.8 against the target 3 (was 2.6 and 3.3): **both below target, marginal, not a verified pass**; the planned rest pose (`arm.LONG_REST_Q`, lift -52 deg) is slack, so it carries 0 N; the earlier centred rest pose would carry 12.6 N (was 9.7).

*Rejected second source:* the XINHUI 1.5 x 15 x 70 mm spring (https://www.amazon.com/dp/B09VPQVGN5, 2 pcs, US$19.12; listing: spring steel, wire 1.5 mm, OD 15 mm, lengths 40-100 mm, "open hook design") has the same kind of hook but, by the same formula, a rate of about 0.6 N/mm (46 mm body, about 31 coils): it would pull about 60 N at the lift stops, above the pin and the 40 N rating, so it is not used.

**Lp = 73.8 mm is under re-check: its derivation adds the hook offset outward; geometry gives about 62.6 mm; the 2026-12-03 slack-point measurement decides (#408).**

**DECISION 2026-12-03 (user): keep the measured 70 mm spring.** Constants (hang test 2026-12-02, single source `src/robot/arms/spring_measured.json`, used by the sim in `ik_chess/ik_chess/spring_law.py` and by `tools/spring_pin_check.py`): k 0.335 N/mm, initial tension 3.1 N, pull starts at 73.8 mm pin-centre distance, F = 0 below that. Boss safety factor at the working peak (+75 deg planning limit, 31.8 N): arm ear 2.2, base boss 2.8, target 3 (below target, not a verified pass). Working peak over the board poses 27.2 N at lift +57 deg, against the assumed 26 N cap. Conditions: run T5 (24 h hold at the reference line) before long sessions, and inspect the arm-ear boss after each session.

| Symptom | Likely cause | First check |
| --- | --- | --- |
| Arm-ear boss whitens (stress whitening) or cracks | bearing/creep above the boss capacity (SF 2.2 at the working peak) | stop; look at the hole edge in raster light; `python tools/spring_pin_check.py` and `--band high`; hold the lift below +57 deg until replaced |
| Pin nut loosens | cyclic load of 3.1-36 N, thread locker missing | torque and thread locker on the M5 nut; washers seated; check the bolt is not bending |
| Spring pops off, or the arm jumps back when the torque drops | hook not closed or not seated between collar and washer; initial tension 3.1 N snaps it back at slack | close the hook, DIN 9021 washer OD 15 outside; 7.0 mm drill bit through the hook (README section 3) |
| Shoulder sags or buzzes | spring slack at that angle (below 73.8 mm pin distance there is no pull) or spring set; servo hunting at low torque | measure the pin-centre distance at that lift (slack below 73.8 mm); hang test again (0 g 0 mm, 454 g 4 mm, 1.239 kg 27 mm) |
| Spring reads slack or tight at the wrong angle | wrong pull start (empty length or hook geometry) or anchors not at 110 mm back / 40 mm up and 58 mm / 25 mm | at upright (lift 0) the pin distance is 86.9 mm, so the spring is stretched about 13 mm past the pull start and pulls about 7.5 N; at lift -57 it is slack (56 mm) |

Fallback if the ear or boss fails: the box's 80 mm spring, then re-measure (hang test), put the new numbers in `src/robot/arms/spring_measured.json` (rate, initial tension, pull start) and re-run `ik_chess/tests/test_spring_law.py` (its pinned constants and forces update with it) and `tools/spring_pin_check.py`.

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

### 4. Base hold-down (anti-tip, issue #61): two C-clamps on the base's rear side ears, with two printed shoes (PROVISIONAL)

**Status: PROVISIONAL.** The design is not final until the margin analysis with PLA masses (#61, #136) AND the physical pull test T11 (`docs/USER_CHECKLIST.md`) both pass. Everything quantitative (loads, safety factors, the placements that fail, the questions for the clamps and the table edge) is in **`docs/ANTI_TIP.md`**, section "DEFAULT base hold-down"; the diagram of where the clamps go is `drawings/cclamp_layout.png`.

- **What holds the robot down:** one C-clamp on each of the stock base's two rear side ears (left AND right, never both on one side, never over a printed ring), the pad on a printed shoe (`stl/cclamp_shoe/Cclamp_shoe.stl`, plate `8_cclamp_shoes`: the pad must sit outside the bracket's sweep, r >= 52 mm from the pan axis), the lower jaw under the table; a cork-rubber mat (friction >= 0.5) under the base; **about 80 kgf per clamp read on a bathroom scale** for the 29.2 N.m envelope (26 kgf covers the working set only). The base stands directly on the table, or on a plate that is itself inside the jaw (a loose plate under the base is not allowed). The table is then the ground (desk mass and floor friction matter: `docs/ANTI_TIP.md`).
- **The stock base has no mounting slots** (the 5 x 8.7 mm diamonds in the STL are lightening vents, never measured as mounting points). Earlier text of this kit that said to bolt the base through its slots, or to bolt a 250 x 250 plate down at its four corners as the main hold-down, is **superseded**: the corner-bolt plate is only the bench alternative and its numbers (`docs/ANTI_TIP.md`, "Red-team findings") describe a plate that no longer carries the robot in the default setup.
- **Alternative (steel, if the clamps are too small or the table edge does not allow it):** the printed locator ring `stl/base_frame_hybrid/` plus four stainless toe clamps (`docs/ANTI_TIP.md`). The all-printed capture frame FAILED its FE and is withdrawn.
- **Second layers of protection:** the software rule (arm tip at most 250 mm above the table outside transit, compact rest pose) and the T11 pull test. The camera pole is independent of the base.
- **Not verified:** nothing is built or pulled; the crushing allowable of the stock base's ear top (assumed 3 MPa), the clamp's actual force and the table edge are unmeasured; the margin analysis with PLA masses is open (#61).

### 5. Shopping list (plain Amazon product URLs, no affiliate tags; availability and prices not checked)

| Item | Qty | Link | Notes |
| --- | --- | --- | --- |
| **Extension spring assortment, CREEYA, 22 pcs: wire 1.2 mm, OD 12 mm, 304 stainless, overall lengths 50-120 mm (use the 70 mm size; 4 of them in the box)** | 1 | https://www.amazon.com/dp/B0D1N3DKYJ | the one spring of the design; the listing states wire, OD and lengths only, no rate or hook ID: measure rate (hang-weight test above) and check the hook (a 7.0 mm drill bit must pass through it). Only the follower is sprung (one spring); the box gives four 70 mm springs. Verified 2026-11-18 |
| 12 V 5 A DC supply, UL listed, 5.5 x 2.1 mm | 2 (one per arm) | https://www.amazon.com/12V-5A-Universal-100-240V-Converter/dp/B0C464B3MH and https://www.amazon.com/100-240V-Supply-Adapter-Switching-5-5x2-1mm/dp/B014W2ZC68 | check centre positive and 12 V with a meter |
| Baltic birch plywood, 12 mm, 12 x 12 in (305 mm), custom sizes available | 1 | https://www.amazon.com/12mm-Baltic-Birch-Plywood-Sheets/dp/B07NQQNS7B | cut to 250 x 250; or MDF/plywood from a hardware store |
| **BENCH ALTERNATIVE ONLY (not the default): M4 nuts and washers, or M4 T-nuts (flange on the UNDERSIDE), 4 per robot; plus M5 T-nuts, 2 per robot** | 1 kit | M4 nuts: hardware store; T-nut/insert assortment: https://www.amazon.com/Threaded-Inserts-Assortment-Hardwoods-Furniture/dp/B0DSJ9KJ34 | through-bolt with a nut under the bench top, or a T-nut flange under the board (>= 1 kN); the M5 T-nuts (flange under the plate) take the M5 x 30 base bolts |
| **M4 x 40 bolts and O12 washers, 4 each per robot** | 1 | hardware store (the M5 stainless kit below has no M4) | one bolt and one O12 washer per corner of the plate (through-bolt: add a washer and nut below) |
| #10 x 50 mm screws, at least 30 mm thread in a solid bench top (alternative to the M4 set, about 450 N, assumed) | 4 per robot | hardware store | **not** #8 x 45 screws |
| M5 x 30 bolts (instead of M5 x 20) for the base-to-plate joint | 2 | the M5 stainless kit below | with the M5 T-nuts, washers |
| 4 screw C-clamps with cork/rubber pads, one 18 mm ply sheet 720 x 800 mm (portable variant only) | 4 + 1 | hardware store | tighten each to >= 200 N |
| Bench board to screw into: 18 mm plywood or the desk top | 1 | hardware store | a sacrificial board; the inserts or screws need the full 18 mm |
| Portable variant: 18 mm plywood sheet 700 x 800 mm (800 x 800 mm for two robots), 6 mm cleats, 4 screw C-clamps (jaw at least 100 mm, throat at least 50 mm) | 1 sheet + 4 clamps | https://www.amazon.com/clp/B07ZWF1RQR (4 inch C-clamps) | front AND rear desk edge, at most 106-123 N each |
| 4 inch C-clamps (fallback only, desk edges) | optional | https://www.amazon.com/clp/B07ZWF1RQR | cannot give the corner lever |
| M5 stainless bolts with nuts and washers (M5 x 30) | 1 kit | https://www.amazon.com/Screws-Assortment-Stainless-Washers-Combination/dp/B0F3XV8NYZ | for the base plate; anchors need no screws |
| 3-pin servo cables, length by the [cable length rule](BOM.md#cable-length-rule) (stock hop cable + at least 160 mm) | 3 per arm | **no confirmed Amazon listing**: STS3215 uses a 3-pin 2.54 mm Molex 5264-style connector (pin 1 GND, pin 2 VCC, pin 3 signal per one listing's servo sheet); generic RC "JR" extensions will not fit | buy from the servo seller, or crimp pre-crimped 22 AWG KK 254 / 5264 cable: https://www.amazon.com/Keszoox-Connector-Assortment-Compatible-Pre-Crimped/dp/B0DCYYWZT7 (check the cable length, housing and "same direction" before buying; not the 160 mm lead kits) |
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
