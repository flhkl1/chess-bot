# Anti-tip: holding the long-arm base down (issue #61, refs #53)

Final arm: upper arm +140 mm, forearm +150 mm, shoulder spring k = 0.302 N/mm, STS3215 12 V (stall 2.94 N.m), 60 g king payload (follower), no payload
(leader). Everything below is computed by `src/robot/analysis/structural/antitip_*.py` and `stability_*.py`; numbers in
`results/structural/stability/` (`antitip_designs.json`, `freebase_*.json`). Slides: `antitip_slide1_candidates.png`, `antitip_slide2_pass.png`,
`antitip_slide3_drawings.png` in the same folder.

> **Revision 2 (red team, PR 66; user decision: the leader stays STOCK).** The design case is the long FOLLOWER only. All "leader" rows, the 90 N yank and the long-leader hand cases in Revision 1 below are superseded (kept for the record in the JSONs). The stock leader is covered by a short check (section "Stock leader"). The recommendation changes in four ways: (1) anchoring only to a fixed bench top or a heavy / clamped platform, never to a loose board; (2) the loads are split into a working set (software rule: TCP at most 250 mm above the plate outside transit, plus the compact rest pose) and an envelope; (3) the desk is part of the ground; (4) a FREE-STANDING heavy platform on rubber feet is now the leading portable candidate.

## Red-team findings and resolutions

Scripts: `antitip_rt.py`, `antitip_rt_follower.py`, `antitip_rt_tiers.py`, `antitip_basejoint.py`, `antitip_stock_leader.py`, `antitip_sim_desk.py`, `antitip_sim_platform.py`; results `antitip_rt*.json`, `antitip_basejoint.json`, `freebase_desk.json`, `freebase_platform.json` in `results/structural/stability/`; slides `antitip_slide4_redteam.png`, `antitip_slide5_portable.png`.

| # | finding | resolution | evidence / status |
|---|---|---|---|
| 1 | "18 mm bench board" is undefined; a loose board is a free sheet | The 250 mm plate is held at its 4 corners ONLY to a bench top that is itself fixed and solid (a real workbench, stated in the kit). A loose board tips: free SF 0.09 (300 x 300), 0.24-0.26 (600 x 400), 0.93-1.17 (800 x 800). Fastener: M4 through-bolt + o12 washer + nut underneath, or a T-nut with the flange on the underside (>= 1 kN); #10 x 50 screws into a solid bench top (~450 N, assumed). #8 x 45 screws are removed from the kit. | `antitip_rt.json`: plate + 4 corners PASSES every working-set case (blocked TCP 112 N, collision stall 150 N, human 30 N 102 N per fastener at SF 2 / 1.5); #8 (250 N) also passes without the yank, which is no longer a design load. |
| 2 | clamped sheet needs both desk edges and a 700-800 mm desk | Stated window: desk 700-800 mm deep, both edges free, 4 clamps (>= 200 N with cork pads) or 4 under-edge hooks. Variants: desk against a wall: front clamps only FAIL (collision stall), rear clamps only pass the working set (the sheet weight carries the tipping) but not the envelope; 600 mm desk: sheet 650 mm deep with the border overhanging, hooks as positive stops (800 N assumed, PASS at mu 0.15), or the free-standing platform (no edge access needed). | `antitip_rt.json`: sheet 720 x 800 + 4 clamps 200 N PASS at mu 0.15 and 0.3; 100 N FAILS at mu 0.15; hooks PASS. Not tested on a real desk. |
| 3 | robot is not attached to the sheet; geometry does not close | 2 x M5 T-nuts (flange under the sheet) + M5 x 30 through the base's own holes, at least 20 mm clear of the edge. Pan axis at least 90 mm from the rear edge (base footprint 61 mm behind the axis, strut sweep 80 mm), sheet 720 mm deep (850 mm with the camera pole on it). | geometry from the MJCF base meshes; the print-kit agent confirms with the real strut STL. |
| 4 | base-to-plate joint carries ~5x the hold-down load | Loads per bolt at SF 2 (1.5 faults), working set: kit 2 x M5, 14 mm behind the pan axis (positions unverified): pull 61 N static, 46 N operating, 225 N blocked TCP, 300 N collision stall, 191 N human 30 N; shear <= 144 N. Envelope (upright arm): 781 N. 4 bolts at the base footprint corners: pull <= 158 N, shear <= 57 N (envelope 399 N). The software rule removes the envelope. | `antitip_basejoint.json`. First-pass FE (structural agent, PR 79, docs/STRUCTURAL_VERIFICATION.md section 11, stock base with its 4 round 5.2 mm holes standing in for the slots, coarse bricks): work set 9 N.m PASS (pocket walls layer SF 3.1-5.6, body 4.9-6.9, 4-hole ears 4.5-6.7; target 2); a 2-rear-hole mount FAILS (ears fore/aft, layer SF 1.3-1.5): spread the pull over 4 holes or use the adapter; envelope 29 N.m FAILS (SF 1.0-2.2), excluded by the software rule. Pan servo bearing PENDING a measurement (hang 3 kg at 0.3 m for 10 min, dial gauge before/after). OPEN: real slot positions / 4-bolt adapter STL from the print-kit agent, then rerun. |
| 5 | the desk is not the ground; upright poses dominate | Working set (TCP <= 250 mm): base moment 9.1 N.m (stall), 6.0 N.m (human 30 N) vs the envelope 29.2 / 22.0 N.m. External loads only (a blocked TCP against the board, pieces, clock or desk top is internal to the platform + desk). Desk 15 / 20 / 30 kg, floor mu 0.15 / 0.3 / 0.5: operating needs no ballast at any mu; a 10 N touch needs none at mu >= 0.3 (14.8 / 9.8 / 0 kg at mu 0.15); a 30 N push (fault, SF 1.5) needs 12.3 / 7.3 / 0 kg at mu 0.3 and 0 at mu 0.5, but 47 / 42 / 32 kg at mu 0.15. Spec: a non-slip mat under the desk legs (mu >= 0.3), or the desk against a wall, or ballast. The compact rest pose is inside the working set by construction (any pose with the TCP <= 250 mm); the explicit pose is requested from the rest-pose agent a5177cd. | `antitip_rt_follower.json`; free-body sim `freebase_desk.json` (desk 15 kg): no lift-off up to 30 N (model: 1.74-3.8 x), slide onset at mu 0.15: sim 1.0 x 30 N vs model 1.15-1.22 x (sim 13% earlier, conservative); none at mu 0.3 / 0.5. |
| 6 | free-standing heavy platform on rubber feet | 720 x 800 x 18 mm MDF (7.8 kg) with the board (1.5 kg) on 4 rubber feet (EPDM / neoprene 40 x 40 x 6 mm, Shore 40-50) of mu >= 0.8. On a rigid base: operating SF >= 2 and a 10 N touch pass with the bare platform, a 30 N push has margin 1.78 on the force without ballast; SF 1.5 on the whole overturning moment needs +6.5 kg ballast at mu 0.8 (+14.6 kg at mu 0.5). On a desk the desk is the ground (row 5): use a 13 kg ballast spec (covers floor mu 0.3 and a 15 kg desk at SF 1.5). No clamp, screw or desk edge. Needs the rule 'TCP <= 250 mm outside transit' and the compact rest pose. | free-body sim `freebase_platform.json`: no lift or slide below 30 N in 12 of 12 cases (ballast 0, 6.5, 12.5 kg); with rigid servos the lift-off is at 1.81 x 30 N vs the model's 1.78 x. Feet mu is an assumption (test below). |
| 7 | clamp preload (hand-tight 100-300 N) | Clamped sheet: tighten to >= 200 N with cork or rubber pads (tool or ratchet, bathroom-scale test); at mu 0.15 100 N FAILS (collision stall), 200 N PASSES. Better: 4 hooks as positive stops (no friction). | `antitip_rt.json`. |
| 8 | T-nut orientation | Flange on the side the bolt tension pulls toward: UNDER the board (hold-down or robot-to-sheet), or a screw-in threaded insert with epoxy. Flange on top: 4 prongs only, 150-350 N. | spec; pull test below. |
| 9 | leader | Leader stays stock (no spring, stock links): see "Stock leader". The 90 N yank is dropped as a design load (a printed yoke fails at ~6 N at the handle, PR 54, so it is not reachable); it stays only as an envelope in the JSONs. | `antitip_stock_leader.json`. |

## CORRECTION (hardware agent, PR #119): the base has no mounting slots; the load path is the printed base capture frame

Rows 3 and 4 above, the "2 x M5 through the base's own slots" lines of the kit (`ASSEMBLY.md`, `README.md`, `BOM.md`, `VERIFY.md`) and the stand-in round holes of the base FE (PR #79, `docs/STRUCTURAL_VERIFICATION.md` section 11) assumed bolt holes or slots in the stock `Base_SO101`. The stock STL has none: the 5 x 8.7 mm diamonds are lightening vents, and the stock SO-101 is held with clamps on its flanges. **The documented load path is now the printed base capture frame** (`hardware/so101_extended_print/stl/base_frame/Base_capture_frame.stl`, built by `tools/build_base_frame.py`, 121 x 120 x 22 mm, 52 g PLA / 42 g ASA, fits the X1C and the MK3S+): the base drops into a pocket with 0.3 mm clearance; lips (4.5 mm thick, 7 mm wide, only where their inner edge is at least 54 mm from the pan axis, 0.3 mm above the flange) hold the flange down; the walls (5 mm, 14 mm high, 4.6 mm below the rotating bracket; measured 5.7 mm vertical clearance to the bracket and strut over all radii) take the horizontal force; four M5 lugs outside the base outline (x +-35 / +-40, z -26 / 76 mm in the base frame, 80 x 102 mm rectangle) bolt to the plate (M5 x 30, T-nut flange under the plate). Nothing depends on a measured slot.

Hand/numerical check (`src/robot/analysis/structural/base_frame_check.py`, `results/structural/base_frame_check.json`; rigid base tipping about its outline edge, lip tension proportional to distance from the pivot, scan over 360 degrees; the lip bears on the flange only where it overlaps the flange's flat top, 450 of the lips' 807 mm2 (red team 2 found the same: 360 mm2 in its model); ASA, in-plane strength 52 MPa, interlayer 17.5 MPa after the 50% knock-down; the lips print flat on the bed so the lip bending acts along the layers). Lips thickened from 3 to 4.5 mm after the first run (bending stress goes with 1/t^2; 75 mm of clearance above the lips' radius):

| load at the base joint | lip tension (total) | lip contact pressure | lip bending stress | lip SF (in-plane, target 2 / 1.5) | per lug pull / shear | lug floor punch SF | M5 bolt pull SF |
| --- | --- | --- | --- | --- | --- | --- | --- |
| working set: 9.5 N.m moment (30 N pushes anywhere, compact rest pose), 150 N horizontal (collision stall) | 341 N | 1.8 MPa | 13 MPa | **3.9** PASS | 89 N / 38 N | 44 | 90 |
| envelope: 29.2 N.m (upright arm, stall), 300 N horizontal | 1050 N | 5.6 MPa | 41 MPa | **1.28 FAIL (below 1.5)** | 274 N / 75 N | 14 | 29 |

**Red team 2 of the frame (PR #66 thread, `results/antitip_redteam2/`; it ran on the first 3 mm-lip geometry; its recommendations are in the checklist as T11 and the shim):** (1) the frame does not carry the 29 N.m envelope (CONFIRMED); only the software rule (TCP <= 250 mm above the plate outside transit, compact rest pose) protects it, exactly as for the plate; (2) **the 0.3 mm gap between the lips and the flange costs placement accuracy**: the base must lift 0.3 mm before the lips work, about 4.5 mrad = 2.9 mm at the TCP at 0.65 m reach (4.9 / 6.8 mm at a 0.5 / 0.7 mm gap), so **fit a 1 mm self-adhesive EPDM foam strip on the flange top under each lip** (compressed to 0.3 mm it preloads the base and takes the gap out; see the checklist); (3) working-set lip stress is plausible but marginal if the load concentrates 3x at the far lip end or the wall's layer adhesion governs (wall layer SF about 2 uniformly, below 1 with a sharp-corner factor 2): an FE of the frame with the real geometry is OPEN, the physical lip test T11 is the gate, and printing the frame in a stiffer/hotter material (PAHT-CF) is the upgrade; (4) no fouling: 5.7 mm clearance to the bracket (4.4 mm with a 2 deg tilt) over all pan angles; (5) lugs pass the working set (pull 227 N, shear 53 N, punching SF >= 4.8), thin for the envelope (SF 1.8); (6) **how the M5 is anchored in the 12 mm plate**: an M5 T-nut with the flange UNDER the plate and a washer on the head; the nut/washer under the plate must clear the bench and the plate's own corner bolts (20 mm in from the edges), so keep the lug bolts inside the plate's central 210 mm square.
The leader pull cases no longer apply (the leader stays stock, clamped on its own flanges). The first-pass base FE of PR #79 (pocket-wall layer SF 3.1-5.6, body 4.9-6.9 at the 9 N.m working set, 2 rear holes failing) remains valid for the pan-servo mount; its "4 round holes" ear loads were for a bolted base that does not exist, so the frame's lug and lip numbers above replace them. An independent red-team recheck of the frame is in PR #66's thread / `results/antitip_redteam2/`.

## Heavy free-standing platform: final spec after red team 2 (PR #119; supersedes the 13 kg ballast of recommendation 1)

Red team 2 (`results/antitip_redteam2/`, own per-sample wrench model) found that **sliding, not tipping, governs**: the 50 N stall force (plus pan torque) against mu x weight, and that the stored "30 N human push" is servo-limited (median 9 N; a full 30 N at the TCP in the working set is 24.5 N.m, not 6.0). Results for 800 x 800 x 18 ply (7.8 kg) + 1.5 kg board and clock + 20 kg ballast (29.9 kg), pan axis 90 mm from the rear edge: margin (largest factor on the wrench before it tips or slides, divided by the target SF; >= 1 passes) 1.26 on the blocked-TCP stall at feet mu 0.4, 0.95 at mu 0.3 (FAIL), all >= 1.5 at mu 0.5; envelope tipping 2.23. Minimum ballast for SF 1.5 on every fault case: about 14 kg at mu 0.4 (800 x 800), 21-23 kg at mu 0.3, 8-11 kg at mu 0.5; the footprint hardly matters. **Ballast only at the four corners or slightly behind the centre, never at the front** (front pair: envelope tipping margin 0.56; rear pair 0.76; corners 1.49). On a desk the desk is the ground: a 30 kg platform on a 15 kg desk at floor mu 0.3 has margin 1.0; at floor mu 0.15 it fails (37 kg ballast needed); a 600 N lean on the edge tips the desk system (0.80). A bump of 117-120 N slides the system (a 60 kg person stopped at 1 m/s moves it about 255 mm).
**Spec: 800 x 800 x 18 mm birch ply, 4 EPDM feet with a measured mu >= 0.5, 25 kg of ballast (five 5 kg weights, sandbags or plates) strapped at four symmetric corners or slightly behind the centre (about 35 kg total: margin 1.45 at mu 0.4, about 1.0 at mu 0.3), a desk of at least 30 kg or against a wall with floor mu >= 0.3, the compact rest pose, and the software rule TCP <= 250 mm outside transit.** If the feet or the desk cannot be shown to have mu >= 0.4 (checklist T10), use the bench (4 corner through-bolts) or the clamped sheet instead: the platform is the portable option, not the safe default.

## Capture frame: structural FE, and why the uplift must go through steel (hardware agent, branch hw-frame)

**FE** (`src/robot/analysis/structural/frame_fe.py`: CalculiX, 1 mm voxel bricks of the frame STL in its print orientation, per-element FDM shell fraction with 6 perimeters, transversely isotropic material from the Bambu data sheets, 50% inter-layer knock-down; loads: lip pressure from the rigid-tilt model over the part of the lip that touches the flange's flat top, plus the horizontal force on the inner wall faces, 8 directions; supports: the bolt-head bearing annulus of each lug). Minimum safety factor over the 8 directions, in-plane (max principal stress, 99.9th percentile vs the in-plane strength) and interlayer (combined tension/shear across the layers vs 50% of the data-sheet z strength, 99.9th percentile; in brackets the single worst element):

| design, material, print orientation | working set 9.5 N.m + 150 N: lips / wall / lug boss, in-plane \| interlayer | envelope 29.2 N.m + 300 N: lips / wall / lug boss, in-plane \| interlayer |
| --- | --- | --- |
| first frame (4.5 mm lips, 5 mm floor), ASA, lips on the bed | 3.4 \| 2.2 / 4.2 \| 1.6 / 3.1 \| **1.05** | 1.13 \| 0.73 / 1.37 \| 0.52 / 1.02 \| **0.34** |
| same, ASA, standing on a side face (build axis x) | 3.5 \| 2.3 / 3.8 \| 3.3 / 3.2 \| 2.1 | 1.15 \| 0.74 / 1.24 \| 1.08 / 1.04 \| 0.69 |
| same, ASA, standing on the rear face (build axis Y) | 4.1 \| 1.5 / 4.6 \| 1.6 / 3.3 \| 2.1 | 1.36 \| 0.49 / 1.50 \| 0.54 / 1.09 \| 0.70 |
| same, **PAHT-CF**, lips on the bed | 5.3 \| 4.0 / 7.0 \| 3.1 / 5.8 \| 2.1 | 1.76 \| 1.31 / 2.3 \| 1.01 / 1.9 \| 0.69 |
| 6.5 mm lips, 7 mm floor, ASA | 4.3 \| 2.3 / 4.2 \| 1.8 / 3.4 \| 1.2 | 1.42 \| 0.76 / 1.42 \| 0.58 / 1.09 \| 0.38 |
| 6.5 mm lips, 8 mm floor, 6 mm walls, ASA | 4.5 \| 2.5 / 4.8 \| 2.0 / 3.6 \| 1.3 | 1.48 \| 0.81 / 1.57 \| 0.64 / 1.19 \| 0.41 |

**Result: no printed variant reaches SF 1.5 at the envelope, and the first frame in ASA does not even meet SF 2 against layer adhesion at the working set (lug boss 1.05, wall 1.6).** (This replaces the hand check above, whose lip-bending SF of 3.9 / 1.28 ignored the interlayer failure of the vertical load path.) The hot spots are the same in every variant: the bosses around the rear lugs and the lip/wall roots at the ends of the lip zone, i.e. the places where the uplift travels through printed material **across its layers** (the load path lip -> wall -> boss -> bolt is vertical, the layers are horizontal; standing the part on a side face moves the problem to the horizontal forces). More lip thickness, a thicker floor, thicker walls, a different print orientation and PAHT-CF each help by 5-30% and none changes the picture (PAHT-CF has the best layer strength and still sits at 1.0 on the wall at the envelope). The fix has to take the printed material out of the uplift path.

**Redesign: hybrid hold-down (`FRAME_HYBRID=1 python tools/build_base_frame.py`, `hardware/so101_extended_print/stl/base_frame_hybrid/`).** The printed ring keeps its job of locating the base laterally (walls, 0.3 mm clearance, 5.8 mm clear of the rotating bracket, prints in the service orientation with flat bottoms, no lips, 176 x 135 x 17.8 mm); the uplift is carried by **four 304 stainless flat bars, 20 x 4 mm, about 60 mm long, used as toe clamps**: each rests with its heel on an elongated printed clamp lug (compression only), is pulled down by an M5 through-bolt (washer, nut or T-nut flange under the plate) and presses with its tip on the flat top of the base flange (two clamps at the rear corners, tips at (+-38, -9) mm, bolts at (+-35, -26); two at the rear sides, tips at (+-50, 28), bolts at (+-64, 28); coordinates in the base frame, pan axis at x = 0, z = 45.2). Two normal counterbore lugs at the front (+-40, 76) only locate. Hand check (`clamp_hybrid_check.py`, rigid-tilt model, 360-degree scan, equal contact stiffness): working set worst clamp 105 N (bolt 172 N); **envelope worst clamp 324 N, bolt tension 530 N: clamp bending 85 MPa = SF 2.5 on 304 stainless, M5 8.8 bolt SF 15, T-nut flange / washer pull-through (1.1 kN assumed) SF 2.1, flange contact pressure 12 MPa**: all >= 1.5. FE of the printed ring under the horizontal forces: see the next paragraph.

## Explicit compact rest pose (rest-pose agent, PR 70)

Follower, 57 mm squares, 25 mm border, 100 mm gap: q = [-110, +14, +87, -83] deg (pan, lift, elbow, wrist), TCP 23 mm up, elbow 355 mm, footprint radius 0.24 m; servo holding torque 0.2 N.m worst joint. `antitip_restpose.py` / `antitip_restpose.json`: gravity + spring at rest plus a 30 N push in any horizontal direction (and up / down) at the TCP, the elbow, the wrist and the highest body: **max base moment 9.5 N.m** (the working-set number, vs 29 N.m for the old tower), SF 1.5 target:
* bench plate + 4 corner bolts: 34 N per fastener;
* free-standing 720 x 800 x 18 MDF platform on rubber feet: tipping SF 1.94 with no ballast (3.3 with 6.5 kg, 4.6 with 13 kg); sliding SF 0.81 (mu 0.8) / 0.50 (mu 0.5) with no ballast, 1.55 / 0.97 with 6.5 kg, 2.30 / 1.43 with 13 kg: the 13 kg ballast spec holds at mu >= 0.8 and is marginal at mu 0.5;
* desk as ground (15 / 30 kg desk): ballast 11 / 0 kg at floor mu 0.3, 0 at 0.5, 44 / 29 kg at 0.15.
The rest pose itself is inside the working set by a large margin. The planner's travel ladder reaches TCP 0.27 m and the transit arcs may exceed 250 mm: the rule should be a check on the commanded target (IK agent's `motion.py`, feasible and cheap per the rest-pose agent, not implemented); a limit of 0.27-0.30 m changes the moments by an estimated <= 10-20% (not computed).

## Recommendation, revision 2 (follower)

1. **Demo day (portable, nothing to screw or clamp): FREE-STANDING heavy platform.** 720 x 800 x 18 mm MDF carrying robot, board, clock (pole independent or the platform 850 deep), 4 rubber feet tested to mu >= 0.8, 13 kg ballast on the platform corners (two 6.5 kg sandbags / water jugs), the compact rest pose and the software rule 'TCP <= 250 mm above the plate outside transit'. Requires a desk with floor friction mu >= 0.3 (non-slip mat under the desk legs) and mass >= 15 kg, or the desk against a wall. Fewer user steps than clamps: place, feet, ballast.
2. **Fallback / slippery floor: the same sheet clamped or hooked at the front and rear desk edge** (>= 200 N clamps with cork pads or 4 hooks; desk 700-800 mm deep).
3. **Lab bench: 250 x 250 x 12 plate with 4 corner through-bolts into a fixed workbench top.**
4. **Open items:** base-to-plate joint FE (finding 4, print-kit + structural), the explicit compact rest pose (rest-pose agent), the real strut STL check, and the tests below.

## Stock leader (user decision: stock links, no spring)

Stock SO-101 leader (`so101_stock.xml`, no payload, no spring), operator force at the handle in any direction over the full joint grid, base footprint (87 x 110 mm) clamped to the table with 2 clamps on its flanges (y +-50 mm, 20 mm behind the pan axis): a 10 N hand (reachable) needs 121 N pull per clamp (SF 2): PASS with 250 N clamps (SF 4.1), FAIL with 100 N clamps (SF 1.65); a 30 N fault needs 385 N per clamp (SF 1.3 with 250 N clamps). Standing the stock leader on the 250 mm plate with 2 rear clamps is worse (229 N for 10 N, 899 N for 30 N): clamp the leader base itself as usual, tightened to >= 200 N. Free-standing it tips at any force (SF 0.01).

## Additional tests (5 minutes each, luggage scale and bathroom scale)

* **Rubber feet mu (platform):** put the platform with ballast (or a 10 kg load on the feet) on the real desk and pull horizontally with the luggage scale at the feet height; mu = F / (m g) must be >= 0.8 (>= 0.6 acceptable with 15 kg ballast).
* **Floor mu of the desk and its mass:** pull the (empty) desk horizontally with the luggage scale at the top: slide force / (m g) >= 0.3, and weigh it (>= 15 kg).
* **Fixed bench:** pull the plate's far edge up with the luggage scale to 15 kgf: no creep of the bench.
* **T-nut / through-bolt:** pull one fastener to 40 kgf (flange under the board).
* **Clamp force:** as in the list above (>= 200 N with cork on the bathroom scale).
* **Tip test of the whole system:** with the arm in the rest pose, pull the TCP sideways with the luggage scale to 30 N: nothing lifts or slides.

The rest of this document is Revision 1 (follower rows remain valid; leader rows are superseded).

## Result in one paragraph

A free-standing plate tips in the task itself: the e7-e5 move lifts it in 64% of its frames (quasi-static) / 66% of the time (MuJoCo free-base).
Operating limits, ballast, lighter links and rear clamps cannot fix it (table below). The smallest change that passes every case, follower and leader, with margin is
**4 hold-downs at the corners of the existing 250 x 250 x 12 mm plate**. Their loads are small (6 N per fastener operating, 112-150 N blocked TCP, 110 N leader hand,
269 N leader yank) but the capacity of the fastener matters: #8 wood screws (250 N) fail the assumed 90 N leader yank, **M4 T-nuts / threaded inserts (600 N) pass with SF 2.0 on
the dynamic yank peak**. Where nothing can be screwed (classroom table): **one 18 mm plywood sheet (700 x 800 mm per robot, or 800 x 800 mm shared by both robots) held by 4 C-clamps at the front AND rear desk edge**
(needs <= 160 N per clamp even with the pads 220 mm inside the edge; hand-tight is 500 N).

## Candidates (smallest change first)

| # | candidate | parts / user steps | worst numbers (11 cases, follower + leader) | verdict |
|---|---|---|---|---|
| K0 | plate free-standing | none | static far reach SF 0.28-0.41, blocked TCP 0.00, e7-e5 SF 0.27 (tips) | FAIL |
| K1 | operating limits only | software | static SF >= 2 only for TCP reach <= 270 mm (a far corner of a 57 mm board needs ~560 mm); to pass the fault case the servo torque limit would have to be <= 2% of stall, which cannot hold the arm's own gravity torque (1.2 N.m) | FAIL (proof) |
| K2 | ballast on the plate | kg of metal | no ballast <= 200 kg passes (sliding at mu 0.3-0.5 and tipping), at the plate centre or at the corners | FAIL |
| K3 | 2 rear clamps (61 N spring clamps / 500 N C-clamps) | 2 clamps | pull per clamp up to 3098 N (leader yank), 1286 N blocked TCP; the clamp lever from the rear tipping edge is 20 mm | FAIL |
| K3c | 4 C-clamps at a desk corner (2 rear + 2 side) | 4 clamps | 605 N vs 500 N (leader yank), all else passes | FAIL (1 case) |
| K4a | 4 corner #8 wood screws | 4 pilot holes + 4 screws | 269 N vs 250 N (yank); sim dynamic peak 250-306 N | FAIL (yank) |
| K4b | **4 corner M4 T-nuts / inserts + M4 x 40 bolts** | 4 holes, 4 inserts, 4 bolts | worst 269 N quasi-static, 306 N dynamic (sim) vs 600 N: **SF 2.0** | **PASS** |
| K4c | 4 corner #10 x 50 screws (30 mm thread) | 4 pilot holes + 4 screws | 306 N dynamic vs ~450 N (assumed): SF 1.5 | PASS (marginal) |
| K5 | one ply sheet 700 x 800 x 18 + 4 desk-edge C-clamps | lay sheet, 4 clamps | <= 106 N per clamp vs 500 N (SF >= 4.7); sheet alone slides (SF 0.04-0.4) and tips in a fault | **PASS** |
| K6 | shared sheet 800 x 800 x 18, 2 robots facing, 4 desk-edge C-clamps | lay sheet, 4 clamps | <= 123 N vs 500 N; 2 rear clamps only: 4598 N, FAIL | **PASS** |
| K7 | lighter links | reprint | helps only the static case; stall, hand and yank loads are servo / human limited | FAIL |

Hooks (a lip under the desk edge, printed or ply, assumed 800 N): same load as the clamps (106-123 N), so they are a slightly more robust replacement for the clamps, not a different geometry. **No hook or clamp at the rear edge alone can resist the base lifting about the rear edge**: the pad is 20 mm from that pivot. The fix is hold-downs at the far edge (or at the corners), which is what K4, K5 and K6 do.

## PASS table, quasi-static wrench model (SF 2 static / operating / hand, 1.5 faults; pull per fastener / capacity, mu 0.3)

Load cases, all within joint limits, full 9 x 9 x 9 x 7 grid, spring on, rotor inertia, only external forces on robot + plate: static (incl. far-reach pose), e7-e5 (the IK agent's torque-feasible path,
50 Hz), AlphaZero trace (both robots), IK-limit accelerations (AMAX, torque capped), stall-bound accelerations, blocked TCP at servo stall in every direction (TCP >= 60 mm from the pan axis),
collision stall, human 30 N (min of 30 N and the servo limit) push or pull, leader static, leader hand 30 N, leader yank 90 N peak.

| case | plate free | plate + 2 rear 500 N clamps | plate + 4 #8 screws (250) | plate + 4 M4 inserts (600) | sheet 700x800 free | sheet + 4 edge clamps (500) |
|---|---|---|---|---|---|---|
| follower static far reach (2) | SF 0.28 | 23 | 9 | 9 | 14.0 | 0 |
| follower e7-e5 (2) | 0.27 | 6 | 6 | 6 | 9.1 | 0 |
| follower AlphaZero (2) | 0.21 | 6 | 6 | 6 | 7.5 | 0 |
| follower IK-limit accel (2) | 0.01 | 313 | 30 | 30 | 0.65 | 0 |
| follower stall-bound accel (2) | 0.01 | 372 | 37 | 37 | 0.61 | 0 |
| follower blocked TCP (1.5) | 0.00 | 1286 FAIL | 112 | 112 | 0.09 | 32 |
| follower collision stall (2) | 0.00 | 1721 FAIL | 150 | 150 | 0.09 | 49 |
| follower human 30 N (2) | 0.00 | 1156 FAIL | 102 | 102 | 0.22 | 20 |
| leader static (2) | 0.34 | 10 | 7 | 7 | 17.3 | 0 |
| leader hand 30 N (2) | 0.00 | 1267 FAIL | 110 | 110 | 0.12 | 31 |
| leader yank 90 N (1.5) | 0.00 | 3098 FAIL | **269 FAIL** | 269 | 0.00 | 106 |

Two robots on one 800 x 800 sheet, both at their worst at the same time (summed per tipping edge): follower AlphaZero + leader hand 30 N 25 N per clamp; follower stall + leader hand 57 N; follower human 30 N + leader yank 90 N 123 N (cap 500 N); free-standing SF 0.00-0.14 (slides); with 2 rear clamps only 977-4598 N FAIL.
A person pulling UP or pushing down 30 N anywhere on the sheet edge: tipping SF 34 with the clamps, 1.19 (single) / 1.35 (two-robot) without.

## Second, independent method: MuJoCo free-base simulation

`antitip_freebase.py`: the base + plate (or sheet + 1.5 kg board) is a free body on four corner feet, table mu 0.3; the long arm with the real spring (spatial tendon, 302 N/m, free length 70 mm), position servos with forcerange +-2.94 N.m, kp 998, kv 2.73, armature, damping, friction loss, joint limits; hold-downs are unilateral explicit springs (50 kN/m) saturating at the pull-out capacity and sliding at the shear capacity. Results (`freebase_ramp.json`, `freebase_traj.json`, `freebase_sheet.json`, `freebase_yank.json`):

* Stall / hand force ramps at the worst sample per tipping edge (follower 50 N stall, leader 30 N), 0.9 x stall to stay off the point where the arm itself collapses:
  fastener pull 60.1 / 62.7 / 62.7 / 61.4 N (follower, quasi-static 60 / 62 / 63 / 61) and 47.8 / 48.6 / 47.0 / 47.1 N (leader, quasi-static 47 / 48 / 46 / 46): **agree within 2% in 8 of 8**.
  Lift-off scale of the free plate: sim 0.043 / 0.081 / 0.059 / 0.060 vs quasi-static 0.030 / 0.064 / 0.046 / 0.048 (the sim detects a 0.3 mm corner rise, so it is later by 0.01-0.02); leader front 0.028 vs 0.015, leader left / right 0.12 vs 0.11. One disagreement: leader rear, the sim already shows a corner > 0.3 mm at rest where the model predicts lift-off at 0.12 (not explained; the screws carry 48.6 N in both).
* e7-e5 (50 Hz command): free plate lifts 66% of the time (model: SF < 1 in 64% of the frames, frame-by-frame agreement 97%), flips up to 242 mm and slides 390 mm; with 4 screws the pull is 2.3 N (model 2.3 N), slip 0.01 mm, corr. 0.92.
* AlphaZero trace, robot 0 (frame time 0.08 s, calibrated so that peak speeds equal VMAX): free plate lifts 26% of the time (model 22%, agreement 89%); screws: sim 6.0 N vs model 2.1 N (the model sees accelerations smoothed at 12.5 Hz; both far below the capacity), slip 0.05 mm.
* Power loss from the far-reach pose (servos off, arm collapses on its joint stops): free plate lifts 110 mm and slides 167 mm; with 4 screws 22 N pull, 1.5 N shear, 0.4 mm lift.
* Leader yank, 90 N for 30 ms: sim peak pull 241-306 N vs 159-179 N quasi-static (dynamic factor 1.5-1.7; 10 ms: 95-110 N; 60 ms: 254-306 N). #8 screws (250 N) are pulled out, M4 inserts hold with margin 2.0.
* Sheet 700 x 800 x 18 with 4 clamps (hold 500 N): no lift (< 0.2 mm), slip <= 0.3 mm, clamp pull <= 9 N and shear <= 15 N in the worst stall / hand samples (model 9 / 0 N); free-standing it slides 22-3060 mm and one stall sample lifts 47 mm.

Differences to remember: the model treats the clamp as a dead preload (Model A), the sim as a stiff unilateral hold (Model B); both pass. The sim uses 4 corner feet (a 4-point support is statically indeterminate, so single feet can be unloaded without tipping, hence lift is measured as corner height).

## What is assumed, and the 5-minute test for each (build checklist)

All hardware capacities are ASSUMPTIONS (typical values for pine / birch ply), not measurements. Tools: a digital luggage scale with peak hold (50 kg), a bathroom scale, a 5 kg weight.

1. **Fastener pull-out (assumed #8 250 N, #10 x 50 ~450 N, M4 insert 600 N).** Fit one fastener in the bench / sheet exactly as built, hook the luggage scale to the head with a loop, pull straight up smoothly to 40 kgf (392 N = 1.3 x the dynamic yank peak of 306 N). It must hold without creep; repeat on the weakest corner. If it fails: longer screw, epoxy the insert, or use a washer-plate.
2. **C-clamp hand-tight force (assumed 500 N).** Put the clamp on the bathroom scale with a spacer, tighten it as you would at the desk (not with a tool): read kgf x 9.81. Needs >= 200 N (the model needs <= 160 N); also check the clamp does not slip off a rounded desk edge by pulling the sheet edge up with the luggage scale to 15 kgf.
3. **Friction mu (assumed 0.3 bare ply on laminate, 0.5 rubber feet).** Put the 5 kg weight on the plate / sheet, pull horizontally with the luggage scale, read the slide force: mu = F / (m g). If mu < 0.2 add rubber feet.
4. **Leader yank (assumed 90 N peak for 30 ms).** Tie a rope between the leader handle and the luggage scale (peak hold), have the operator yank the handle as hard as is plausible, read the peak. Redo the design check if the peak is above 90 N (loads scale linearly).
5. **Servo stall force at the TCP (model: up to 50 N at the capped directions, 18 N pressing down at far reach).** At a pose, pull the TCP with the luggage scale until the arm yields; compare.
6. **Desk edge.** Edge thickness <= the clamp throat (>= 50 mm) and the desk depth >= sheet depth minus the pad inset (pads 20-220 mm in cost only +50 N); no rounded or bevelled edge (use a printed hook or clamp pads otherwise).

## Does the robot stay functional?

* Reach: `reach.evaluate('long', ...)` with the pan axis at `layout.recommended_gap(border)` (100 mm for borders <= 40, 113 mm for 41-51 mm) gives **64/64 squares at <= 15 deg (G15, W15, A15 all true)** for 45, 51 and 57 mm squares and borders 10, 25, 40, 51 mm. The hold-down changes nothing about the pan-axis position, so reach is unchanged.
* Plate placement with the pan axis 45 mm from the plate front edge: the front edge is 55 mm (borders <= 40) or 68 mm (border 51) from the playing area, clearing the border by 15 mm (40 mm border) to 45 mm (10 mm border); the front screw heads are 75-88 mm from the playing area. Back to the plate: 205 mm behind the pan axis.
* Spring strut sweeps 80 mm behind the pan axis; the nearest screw is 108 mm (front screws at +25 mm, +-105 mm) and the rear ones 213 mm. The base housing is 87 x 110 mm (x -61 ... +26 mm, y +-55 mm from the pan axis) and does not touch the screws. The real strut STL has not been loaded: the print-kit agent should confirm with the STL.
* Clock, trays, captures: they sit beside the board at >= border + 35 mm, in the range of the board, never over the plate (the plate ends 45 mm ahead of the pan axis). On the sheet they are on the same platform (sheet width 800 mm: board 456 + trays + clock on one side, robots offset 100 mm).
* Board: pressing 50 N stall into the board exceeds the board's friction (4.4 N per kg), so the board needs locating stops (6 mm ply cleats) on the sheet; on a free board the pressing force is internal to the sheet only if the board is fixed to it.
* UPDATE (camera agent, PR 95, after the rest-pose change): pole base now about (+240, -187) mm for borders 15 / 25 / 35 (237, -168 for 51), i.e. about 190 mm behind the pan axis; on the sheet it needs >= 220 mm behind the pan axis (about 870 mm deep) and 290 mm to the right; independent desk-edge clamp >= 190 mm behind the pan axis recommended. Mass, foot (60 x 60 mm) and COM unchanged. The older numbers below are superseded.
* Camera pole and `overhead_pose()` (camera agent's data, 57 mm squares): pole base at about (+230 mm right, -165 mm behind) the pan axis, lens 660-690 mm high, about 0.6 kg with its centre of mass 0.45 m up (estimate, not weighed). It cannot stand on the 250 mm plate (230 mm to the side, beside the hold-down screws, and 165 mm behind the pan axis where the plate ends 205 mm behind) and it is not on my 700 x 800 sheet either (the sheet ends only 52 mm behind the pan axis). Preferred: clamp the pole independently to the desk edge behind the robot. If it should stand on the sheet, the sheet must extend >= 200 mm behind the pan axis (depth 850 mm instead of 700 mm, pan axis 200 mm from the rear edge) and the pole base be fixed to it with its own screws. A 10 N sideways bump at the lens (0.69 m) is a 7 N.m moment, which the 4 edge clamps carry at a fraction of their 500 N (the 106 N worst case is the arm itself); the pole's 0.6 kg only adds to the restoring weight. Not simulated.
* Two robots: 800 x 800 sheet, robots 52 mm in from opposite edges, pan axes 682 mm apart at gap 113 mm.
* Print bed: no printed part is needed; an optional printed hook <= 120 x 60 mm fits the 250 x 210 mm bed with margin.
* Cables and leader workspace: cable drag (a few N) is negligible against the fastener shear (<= 59 N) and pad friction (150 N each); the leader workspace is unchanged (it is the same plate with the same pan axis).

## What the user must do

Bench: cut / use the 250 x 250 x 12 plate, drill 4 holes o5.5 mm 20 mm from the corners, fit 4 M4 T-nuts or threaded inserts in an 18 mm ply bench board, bolt the plate down (M4 x 40 + o12 washers), place the robot base (pan axis 45 mm from the front edge). Desk: cut the 700 x 800 x 18 mm sheet (or 800 x 800 for two robots), put the board against the cleats, clamp 4 C-clamps (>= 100 mm, throat >= 50 mm) to the front and rear desk edge, pads at y = +-250 mm. Then run the checklist.

## Caveats

* The 90 N leader yank, the 1.5 kg board + clock, the hardware capacities and mu are assumptions (tests above). Everything else is computed.
* Stall forces are capped at 50 N in directions where the servos never reach stall (arm stretched along the force); 0.1% of the samples hit that cap.
* The free-base sim covers one robot per plate; the two-robot case uses the quasi-static model with both robots at their worst on the same tipping edge (conservative), plus the real AlphaZero trace of both robots (no frame-wise sum of both robots was run in the sim).
* The sim holds are explicit springs (dt 0.0005 s trajectories, 0.0002 s for the yank); at dt 1 ms they chatter, so those numbers were discarded.
