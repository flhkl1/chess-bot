# Structural verification of the long-arm SO-101 (issue [#53](https://github.com/flhkl1/chess-bot/issues/53), PR [#54](https://github.com/flhkl1/chess-bot/pull/54))

> **STATUS (2026-11-21): NOT FINAL, and ASA numbers are history.** The material is now PLA only on the Bambu X1C (user decision 2026-11-20). The FE tables below were computed with PLA constants of 3200 MPa (the Bambu PLA Basic data sheet says 2680 / 2160 MPa: sag +19%) and the pocket-wall heat limit has become a hard gate of **45 C** (test T7 in `docs/USER_CHECKLIST.md`, no ASA fallback). The PLA recompute (masses, FE with interlayer strength, creep under the spring preload, heat, spring sizing) is open: **#136**, tracked in **#138**. The base-joint rows that assumed bolts through base slots are superseded (the stock base has no slots; the C-clamp hold-down is in `docs/ANTI_TIP.md`). "PASS" below means "passed with the stated, now outdated inputs".


Question: with real statics / FEA software, is the long-arm SO-101 (follower and leader) **stable** and are the **stresses acceptable everywhere**? Point studied: upper arm +140 mm (plate 282.2 mm), forearm +150 mm (plate 280.7 mm), 57 mm squares, shoulder spring 0.302 N/mm / 70 mm free length (the earlier +125/+125 point was bracketed as a cross-check). Simulation does not replace a physical test: the last section is the test plan.

> **User decision (follow-up PR #74, #71): the LEADER arm stays STOCK** (`docs/LEADER_STOCK.md`). Every long-leader result below (rows 10, 10b, 11, 11b, 11c, the standing-printed yoke pieces, the leader hand-force and yank cases in the stability tables) is kept as an **archived alternative** and is NOT part of the verdict for the system as built. The follower rows are unchanged.

## PASS / FAIL / PENDING (not final: see the status box) (SF = safety factor; targets 3 sustained, 2 transient, 1.5 base fault)

| # | check | SF found (target) | status |
|---|---|---|---|
| 1 | Forearm plate, all loads incl. servo stall | in-plane >= 9.0, layer >= 3.6 (2-3) | PASS |
| 2 | Upper-arm plate (gusseted ear, 1.8 mm bricks), 11 cases incl. stall | in-plane >= 8.1, layer >= 4.1 sustained / >= 3.0 stall (3 / 2) | PASS |
| 3 | Spring ear root, first ear (v1) | layer 2.2 sustained (3), 1.9-2.9 stall (2) | FAIL |
| 4 | Spring ear root, print kit's gusseted ear (6 perimeters) | layer 9.7 sustained, 7.3-8.2 stall at 1.8 mm bricks (v1: 5.0 at 2.4 mm, 2.2 at 1.5 mm); target 3 / 2 | PASS |
| 5 | Shoulder bracket + spring post (31 N max spring) | in-plane >= 5.8, layer >= 3.9 (2); 100 N design load layer 0.8 | PASS (spring < 45 N) |
| 6 | Horn screws, 4 x M3 at stall | bearing SF 8-16 vs yield (2) | PASS |
| 7 | Horn-hole layer adhesion in the yoke at stall | 1.8 (tets) - 3.3 (bricks) (2); operating 4.5 (3) | MARGINAL: 6 perimeters around the holes |
| 8 | Servo ear screws | bearing 6.3-9.4, pull-out 2.9 (2) | PASS |
| 9 | Servo spline / horn slip | not published | PENDING (test 2) |
| 10 | Leader forearm, flat print, 20 N hand force | layer 1.1-1.6 (2); allowable 11 N | NOT USED: leader stays stock (see `docs/LEADER_STOCK.md`); archived alternative. Archived result: FAIL at 20 N |
| 10b | Leader forearm, elbow-end piece printed standing on its cheek (print-kit-fixes `..._split_A_yup`, layers normal to y), 11 hand-force cases, 2.4 mm bricks | layer 2.8-3.5 down / up at the far and bent pose, 3.3 lateral (2); in-plane >= 3.8; allowable about 28 N at SF 2, 30 N gives 1.6-1.9 | NOT USED: leader stays stock (see `docs/LEADER_STOCK.md`); archived alternative. Archived result: PASS at 20 N; FAIL against the 30 N / SF 3 request (1.8 mm run queued) |
| 11 | Leader upper arm, flat print, 20 N hand force at the far pose (14 N.m at the shoulder) | in-plane 2.0-3.5, layer **0.63-1.2** (2); allowable about 6 N (4.5 N.m) | NOT USED: leader stays stock (see `docs/LEADER_STOCK.md`); archived alternative. Archived result: FAIL at 20 N |
| 11b | Leader upper arm, shoulder-end piece B printed standing (print-kit-fixes PR #72, layers normal to the lift axis), 11 hand-force cases, 2.4 mm bricks | layer 1.4-1.8 down / up (far and bent), 1.4-1.5 lateral; in-plane 1.9-2.5 down / up (2); allowable about 14 N down / up, 10 N lateral at SF 2; at 10 N all layer SF >= 2.8 | NOT USED: leader stays stock (see `docs/LEADER_STOCK.md`); archived alternative. Archived result: FAIL at 20 N (SF 1.4), PASS at a 10 N cap (1.8 mm re-run queued, #71) |
| 11c | Follower upper arm with the standing piece B, 11 cases incl. servo stall and the vertical ear pin, 2.4 mm bricks | in-plane >= 8.2; layer >= 4.0 (ear root sustained 7.9) (3 / 2) | NOT USED: leader stays stock (see `docs/LEADER_STOCK.md`); archived alternative. Archived result: PASS |
| 12 | Splice strength (plates, bolts, tenon) | >= 14 (2) | PASS |
| 13 | Splice slip, friction-grip version (4 x M3) | 2.3-4.8 as tightened, 1.1-1.3 after creep at stall (1.5) | FAIL after creep (superseded) |
| 13b | Splice, bearing version (print-kit-fixes: 4 x 3 mm reamed dowels per rail, bolts carry no shear) | dowel bearing in PLA >= 14.7, pin shear 55, embedment 0.004 mm = 0.4 mrad = 0.17 mm at the TCP at stall (3 / 2) | PASS if the holes are reamed to zero slop (a 0.1 mm loose fit would give 4 mrad = 1.9 mm); stiffness: splice zone has plates only, still stiffer than the cored rail |
| 14 | Servo torque with the spring, far corner | 2.2 (1.5) | PASS |
| 15 | Servo torque without the spring | 1.2 (1.5) | FAIL (spring required) |
| 16 | Base: plate free-standing / 2 rear clamps | 0.0-0.4 / needs 311-801 N vs 500 N | FAIL |
| 17 | Base: plate + 4 corner hold-downs, #8 wood screws (250 N) | worst pull 6 N operating, 112 N blocked TCP, 150 N collision stall, 102 N human 30 N, 110 N leader hand 30 N: SF >= 1.7 (1.5-2); leader yank 269 N exceeds 250 N | PASS except the leader yank (FAIL) |
| 18 | Base: plate + 4 corner M4 T-nuts / inserts (600 N) | same loads; against the dynamic yank peak 306 N: SF 2.0 | PASS (recommended) |
| 19 | Base: 18 mm ply sheet (700 x 800 per robot, 800 x 800 shared by two) + 4 desk-edge C-clamps (500 N hand-tight) | <= 106 N per clamp (123 N for two robots); 2 rear clamps alone need 4598 N | PASS with 4 clamps / FAIL with 2 |
| 20 | Spring torque sign (lash side), pan axis 70 mm | 4-6 of 128 poses flip | FAIL; PASS at 100 mm |
| 21 | TCP error budget (+-0.5 deg backlash assumed) | 13 mm worst case, 7 mm RSS (few mm) | FAIL on paper; PENDING measurement (section 9) |
| 22 | Creep, fatigue (plates) | 1.2-2.5 MPa vs 15.7 MPa sustained, 13.5 MPa 1e6 cycles | PASS |
| 23 | CalculiX vs scikit-fem | displacement 7e-7, stress +11% | PASS |

## Verdict (read this first)

| question | answer |
|---|---|
| Will the links break? | **No.** At servo stall (2.94 N.m, the largest torque the servos can apply) the 99.9th-percentile principal stress in the PLA shell is 3-5 MPa against 45 MPa yield: in-plane safety factor (SF) >= 9 everywhere on both plates, shoulder bracket SF >= 5.8. The links are not the weak point. |
| Weakest printed spots | (1) the **spring-ear root** on the upper arm (layer adhesion, SF 2.2 sustained with the first ear, below the target 3; the print kit's gusseted ear is re-checked below), (2) (archived, the leader stays stock) the **long-leader yokes** (horn-screw holes at the elbow end of the forearm and the shoulder end of the upper arm) when a 20 N hand force leans on the handle at the far pose: layer SF 1.1 (forearm) and 0.63 (upper arm); the horn pattern holds about 4.5 N.m at SF 2, i.e. a 6 N pull at 0.7 m (upper arm) or 11 N (forearm) at the handle; this is beyond what a backdriven servo transmits unless the joint sits on its stop, (3) the **splice** of the two-piece links is slip-critical (friction grip), strength is fine. |
| Will the robot tip over? | **Yes with the planned base**: the 250x250x12 mm plate, free-standing or with 2 rear clamps (61 N), fails every case, including the static far reach. The base lifts about the REAR edge when the TCP presses down or the leader is pulled, and tips about the FRONT edge when the arm hangs out. **Fix: hold the plate down at its 4 corners** (20 mm from the corners; worst pull per fastener 6 N operating, 112 N blocked TCP, 150 N collision stall, 110 N leader hand pull at 30 N, 269 N for a leader yank assumed at 90 N peak / 30 ms): #8 wood screws (250 N) cover everything except the yank, **M4 T-nuts or inserts (600 N) pass everything with SF 2.0 at the yank**; or clamp a 700 x 800 x 18 mm plywood sheet to the desk at 4 points (<= 106 N per clamp against 500 N hand-tight). See the stability section; details in `docs/ANTI_TIP.md` (PR #66). |
| Servo torque | Without the spring the shoulder needs 2.4 N.m at the far corner (stall 2.94, 82%): the spring is required. With the spring the shoulder needs 1.33 N.m (45% of stall) at the far corner and 1.05 N.m at most over the 128 grasp/carry poses. |
| Placement accuracy | **Fails the "few mm" budget on paper**: +-0.5 deg servo backlash on pan/lift/elbow/wrist stacks to 13 mm worst case (7 mm RSS) at the far squares, dominated by the pan joint (reach 0.66-0.71 m). Link sag adds up to 3.3 mm (deterministic, repeatable), encoder resolution 1.2 mm. Gravity and the spring keep the lift and elbow gear lash on one side at 124 of 128 poses, so those two contribute a repeatable offset, not random play; the pan joint has no gravity load and its play is random. Measure the real backlash first (test plan). |
| Spring sign flips | They come from gravity, not the spring: the centre of mass crosses the shoulder axis at lift about -45 deg while the spring is slack. Fix: **put the pan axis 100 mm (not 70 mm) from the board edge**; then the shoulder torque has one sign at all 128 poses and the lowest lift is -49.5 deg (inside the -58 deg soft limit; at 70 mm four poses need -66.5 deg). The arm agent adopted it (`layout.near_gap`). |

## 1. Inputs and model

* **Geometry.** Final STLs of the print kit (`hardware/so101_extended_print/stl/`): upper arm with spring ear, forearm, shoulder bracket with spring post, the two-piece splice (branch `print-kit-split`). The print frame of every link is found from the hole centres and the servo pockets (joint axes run along print y, so motion-plane bending goes through the 24.5 mm build direction; layers are the x-y planes). MuJoCo body frames map to the print frames with 0.1-0.5 mm error (`structural/common.py`).
* **Material (FDM PLA, modelled honestly).** The slicer settings of the print kit (4 walls x 0.42 mm, 5 top / 3 bottom layers, 20% gyroid) are applied per element: the volume fraction of solid shell (distance to the STL surface below the wall / skin thickness) is sampled in every element, and the element stiffness is `f * E_shell + (1 - f) * 0.2 * E_shell`, transversely isotropic (E_xy 3200, E_z 2700, nu 0.35, G_xz 1000 MPa). The stress in the shell is `sigma_element / s`, the stress in the infill core is `0.2 * sigma / s`. Check: the model's mass fraction is 0.41 against 0.43 from the slicer's filament estimate (upper arm). Strengths (typical datasheet values, not measured): yield 45 MPa in plane, 30 MPa tensile and 18 MPa shear across layers, **50% inter-layer knock-down** (sensitivity 40-60% in the table notes). PETG: E 2000 / 1800 MPa, 45 / 28 / 17 MPa; stresses are the same, deflections 1.6x.
* **Loads (from MuJoCo rigid-body dynamics of the generated +140/+150 model, validated: the axis component of the transported joint moment equals `qfrc_inverse` to 1e-15).** Interface wrenches (6-D) at both joints of each link in its print frame, plus own weight/inertia and the spring force at the printed ear. Cases: static far reach to the corner of a 57 mm board with a 60 g king (with / without spring); horizontal full stretch; the scanned worst static pose for each link; servo **stall** with the TCP blocked (down, up, push in, push out, lateral/pan stall) at the far pose; operating dynamics = the torque-feasible accelerations (see below); leader with a 20 N hand force in 5 directions at two poses; handling/transport (lifting the arm by the upper link) is enveloped by the stall cases (hanging masses 2.5 N + 3.9 N, times 2 for a jerk, give < 700 N.mm against 3000 N.mm at stall).
* **Dynamics.** The IK player's limits (VMAX 3/2.2/2.6/3.4 rad/s, AMAX 40/30/40/60 rad/s^2) need 9 N.m at the shoulder at the far pose, 3x the 2.94 N.m stall, so they cannot be delivered; torque-capped accelerations are about 6-20 rad/s^2 (lift/pan/elbow) and the structural dynamic load is bounded by the stall envelope. Treat `dyn_IK_torque_achievable` as the operating case (it equals the scanned worst static case with 80% of stall used) and the IK-commanded case as obsolete.
* **Load application.** Horn torque as tangential bearing loads on the 4 horn-screw holes (bolt circle r = 7.2 mm), joint forces on the two prongs from the equilibrium of the moments, servo reaction as a rigid distribution on the servo-pocket lining (nodes within 0.7 mm of the servo surface), own weight and the spring as consistent nodal forces; minimal 3-2-1 supports, support reaction < 0.1 N in every run (the load sets are in equilibrium by construction and checked).
* **Solvers.** CalculiX 2.23 (`ccx`, C3D8I bricks and C3D10 tets, one factorisation per case set) with scikit-fem P2 tets as an independent solver. Meshes: gmsh tets for the original +125 STL; the print kit's forearm and spring-ear STLs carry sliver triangles / self-overlapping facets (gmsh "wrong topology", TetGen "self-intersections"), so they are repaired (pymeshfix = union) and voxelised into 1.2-2.4 mm bricks (`structural/vox.py`).

## 2. PASS / FAIL table

Targets: SF >= 3 for sustained loads (gravity, spring: PLA creeps), >= 2 for transient/fault loads (servo stall, hand force), 1.5 for the base in the fault case. Stress = 99.9th percentile of the shell material over a region (singular corners reported separately). In-plane SF = 45 MPa / max principal stress; layer SF = 1 / sqrt((sigma_zz/15)^2 + (tau/9)^2) (50% knock-down).

| part | load case | result | SF (target) | verdict |
|---|---|---|---|---|
| Forearm plate (follower) | operating far reach + spring (sustained) | rails 1.2 MPa, yoke 1.8 MPa | in-plane 25.6, layer 9.2 (3) | **PASS** |
| Forearm plate | servo stall, 5 TCP directions + pan stall | rails 2.3-3.3 MPa, yoke 3.3-4.4 MPa | in-plane >= 9.0, layer >= 3.6 (2) | **PASS** |
| Upper arm plate (follower), spring ear v1 | far reach + spring (sustained) | rails 1.2 MPa; ear root sigma_zz 3.1 + tau 3.6 MPa | in-plane 22.7; layer **2.2** (3) | **FAIL (ear root)** |
| Upper arm plate, spring ear v1 | servo stall (5 directions + lateral) | yoke 3.4-4.6 MPa | in-plane >= 8.8; layer 1.9-2.9 (2) | marginal (stall_lateral 1.9) |
| Upper arm plate, gusseted ear (print-kit-split) | far reach + spring, stall | ear root layer 9.7 sustained, 7.3-8.2 stall (1.8 mm bricks) | in-plane >= 8.1, layer >= 3.0 (3 / 2) | **PASS** |
| Leader forearm plate, 20 N hand force at the handle | down / up at the far and bent pose | yoke 6-7 MPa | in-plane 3.1-3.5, layer **1.1-1.6** (2) | **FAIL at 20 N**, PASS up to about 11 N |
| Leader upper arm (gusseted ear plate) | 20 N hand force, 5 directions, 2 poses | yoke 17-18 MPa at 20 N | in-plane 2.0-3.5, layer **0.63-1.2** (2) | **FAIL at 20 N**, PASS up to about 6 N (4.5 N.m joint torque) |
| Shoulder bracket (Rotation_Pitch) + spring post | stall, far reach, spring working max 23.6 N / hard stop 31.2 N | post 2.7 MPa, pocket body 6-8 MPa, pan flange 2-6 MPa | in-plane >= 5.8, layer >= 3.9 (2), sustained layer 4.4 (3) | **PASS** |
| Spring post at the 100 N design load | 100 N on the pin | body 30 MPa, pan flange layer SF 0.8 | in-plane 1.5, layer 0.8 | **FAIL** at 100 N: keep the spring below about 45 N (it peaks at 31 N at the hard stop) |
| Horn screws (4 x M3 on r = 7.2 mm) | servo stall 2.94 N.m | 102 N per screw, bearing 3-6 MPa in PLA | 8-16 vs yield (2) | **PASS** |
| Horn screws, only the 2 front top screws (+5, +-5 mm; the two at x = 34 are blocked by the springpost bracket, #427) | arm weight moment, accelerations, blocked TCP, pan stall (`horn_screws.py`, `results/structural/horn_screws.json`) | pan stall shear 208 N per screw (4 screws: 104); tilt tension about 3.3x the 4-screw layout (static far reach about 290 N vs 87 N per screw at an ASSUMED 10 mm support radius); no restraint against the rear edge lifting if the support radius is under 5 mm; the spring is internal and adds nothing (spring on/off wrench identical to 1e-15) | assumed head pull-through 120 N sustained / 300 N transient (NOT measured) | **NOT VERIFIED, likely FAIL for dynamic and fault loads; depends on where the 4 bottom screws sit (#427)** |
| Servo ear screws (couple 2.94 N.m over 20.5 mm) | stall, press fit carrying nothing | 72 N per screw, bearing 5-7 MPa; M2 thread pull-out capacity about 210 N | bearing 6.3-9.4; pull-out 2.9 (2) | **PASS** |
| Servo spline / horn | stall | vendor rated for stall, slip torque not published | - | test (test plan item 4) |
| Splice (two-piece link), strength | stall (worst case: 92 N per fish plate, 46 N per bolt) | plate net tension 1.5-2.5 MPa, bearing 2-3 MPa, M3 shear SF 61-70, tenon shear < 0.1 MPa | >= 14 (2) | **PASS** |
| Splice, slip (friction grip, 4 x M3 at 0.25 N.m with washers, mu 0.25) | operating / stall | SF 2.3-4.8 as tightened, **halves after PLA creep** | stall 1.1-1.3 after creep (1.5) | **CONDITIONAL**: re-torque after 24 h, add washers; slip would rotate the joint 20 mm.rad (9 mm at the TCP) |
| Servo torque (12 V STS3215, stall 2.94 N.m) | far corner with / without spring | shoulder 1.33 / 2.41 N.m | 2.2 / 1.2 (1.5) | PASS with spring; **FAIL without** |
| Base: 250 x 250 x 12 mm plate | static far reach, free-standing | tips about the front edge | 0.41 (2) | **FAIL** |
| Base: plate + 2 rear clamps (61 N, 500 N rated) | stall / collision / leader hand pull | needs 596-801 N | - | **FAIL** |
| Base: plate + 4 corner screws or 4 M4 inserts | all cases, follower and leader | <= 72 N per fastener | capacity 250 / 600 N: 3.5 / 8 | **PASS** |
| Base: 600 x 600 x 18 sheet free-standing | dynamic / stall / hand | tips (SF 0.04-0.43) | - | **FAIL** |
| Base: 600 x 600 sheet + 4 corner screws | all | <= 43 N per screw | capacity 300 N | **PASS** |
| Plate stiffness (corner screws) | stall fault | tilt 0.06 deg, TCP 0.7 mm | - | PASS |
| TCP error budget | 128 grasp / carry poses | backlash 13 mm worst case (7 mm RSS), sag 3.3 mm, encoder 1.2 mm | few mm | **FAIL on paper** (measure backlash) |
| Creep / fatigue | sustained stress | links 1.2 MPa, ear 1-3 MPa | allowable 15.7 MPa (23 C), 9 MPa (45 C) | PASS; test the ear |

## 3. FE results

### 3.1 Links (follower), CalculiX, PLA, 11 load cases, per region

Hot-spot stress is the 99.9th percentile of the max principal stress in the shell material; the table gives the worst region (horn end, rails, pocket end, transition). Full numbers: `results/structural/fe/*.json`, tables `results/structural/tables.md`. Stress maps in the deck (`results/structural/feh/`): the stress is highest in the bottom skin around the yoke and at the rail-to-end transitions, as bending theory says, and the pocket end is almost unloaded (the servo body carries it).

| link (mesh) | case | class | target SF | in-plane SF (region) | layer SF (region) | verdict |
|---|---|---|---|---|---|---|
| forearm, 1.5 mm bricks | `static_far_spring` | sustained | 3 | 25.6 (horn_end) | 9.2 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `static_horiz_spring` | sustained | 3 | 25.0 (horn_end) | 9.0 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `static_scanworst_spring` | sustained | 3 | 21.6 (transition) | 9.9 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `static_scanworst_fore_spring` | sustained | 3 | 21.6 (transition) | 9.9 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `stall_down` | transient | 2 | 13.5 (horn_end) | 4.9 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `stall_up` | transient | 2 | 15.9 (transition) | 7.4 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `stall_push_in` | transient | 2 | 10.2 (horn_end) | 3.6 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `stall_push_out` | transient | 2 | 9.0 (transition) | 4.6 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `stall_lateral` | transient | 2 | 20.7 (horn_end) | 8.0 (horn_end) | **PASS** |
| forearm, 1.5 mm bricks | `stall_lateral_mid` | transient | 2 | 19.7 (horn_end) | 7.6 (horn_end) | **PASS** |
| upper arm, ear v1, 1.5 mm bricks | `static_far_spring` | sustained | 3 | 22.7 (horn_end) | 2.2 (rails) | **FAIL** |
| upper arm, ear v1, 1.5 mm bricks | `static_horiz_spring` | sustained | 3 | 19.3 (horn_end) | 2.1 (rails) | **FAIL** |
| upper arm, ear v1, 1.5 mm bricks | `static_scanworst_spring` | sustained | 3 | 12.1 (horn_end) | 3.8 (horn_end) | **PASS** |
| upper arm, ear v1, 1.5 mm bricks | `static_scanworst_fore_spring` | sustained | 3 | 12.9 (horn_end) | 4.1 (horn_end) | **PASS** |
| upper arm, ear v1, 1.5 mm bricks | `stall_down` | transient | 2 | 10.1 (horn_end) | 2.1 (rails) | **PASS** |
| upper arm, ear v1, 1.5 mm bricks | `stall_up` | transient | 2 | 9.7 (transition) | 2.5 (rails) | **PASS** |
| upper arm, ear v1, 1.5 mm bricks | `stall_push_in` | transient | 2 | 13.1 (horn_end) | 2.2 (rails) | **PASS** |
| upper arm, ear v1, 1.5 mm bricks | `stall_push_out` | transient | 2 | 14.7 (pocket_end) | 2.3 (rails) | **PASS** |
| upper arm, ear v1, 1.5 mm bricks | `stall_lateral` | transient | 2 | 17.4 (pocket_end) | 1.9 (rails) | **FAIL** |
| upper arm, ear v1, 1.5 mm bricks | `stall_lateral_mid` | transient | 2 | 8.8 (pocket_end) | 2.1 (pocket_end) | **PASS** |

With the gusseted ear (upper arm, 1.8 mm bricks, all 11 cases) the `rails` layer SF at the ear root is 9.7 sustained and 5.9-11.3 across the stall cases instead of 2.2; the weakest remaining spot is the yoke holes (layer SF 3.0 stall down, 3.7-6.6 otherwise).

### 3.2 Spring ear

The first ear (v1) has a sharp inside corner where its I-section strut meets the rail (print x = 70, y = 66, z = -2 mm, ear printed pointing up): sigma_zz 3.1 MPa and tau_xz 3.6 MPa at the 25 N working load, interlayer SF 2.2 with 1.5 mm bricks, and the hot spot **grows as the mesh is refined** (SF 5.0 at 2.4 mm), the signature of a singular corner; beam theory gives a nominal strut stress below 1 MPa. The print kit's gusseted ear (root widened from +-9 to +-15 mm over the last 10 mm, 6 perimeters; branch `print-kit-split`) gains 1.5-1.7x at equal mesh (layer SF at the ear root, 2.4 mm bricks: far reach 5.0 -> 8.7, stall down 4.7 -> 7.1, push-in 4.8 -> 7.1) and with 1.8 mm bricks and all 11 follower cases (`results/structural/fe/upper_e140_150_g18_PLA.json`) the ear-root layer SF is 9.7 sustained and 7.3-8.2 at servo stall, the weakest layer SF anywhere on the upper arm is 3.0 (yoke holes, stall down), in-plane SF >= 8.1: PASS for 3 sustained / 2 transient. A real root fillet R >= 3 mm is still advisable because a sharp inside corner never converges. Spring post on the shoulder bracket: SF 16 in-plane / 11 layer at 27 N, but at the 100 N design load the pan-flange layer SF falls to 0.8: the spring must stay below about 45 N (31 N at the hard stop).

### 3.3 Credibility

* **Mesh convergence (forearm, voxel bricks, stall push-in; 1.5 mm is production).** Rail stress 2.03 / 2.28 / 2.29 MPa for 2.4 / 1.8 / 1.5 mm (converged, 0.4% last step); the yoke hot spot 2.9 / 2.6 / 3.3 MPa varies +-12% (hole staircase); distal rotation 13.0 / 14.9 / 16.1 mrad (+8% last step), hand beam 14.5 mrad. Peak stresses at sharp inside corners (ear root, rail-to-end steps) do **not** converge (singular): they are reported at the 99.9th percentile and the real geometry needs the fillets requested from the print kit.
* **Hand beams vs FE (rails), 22 cases on both plates.** Median difference 10%; half the cases within 10%, 82% within 30%, full range -41% to +87% (largest: upper arm lateral stall at mid pose, FE 2.7 vs hand 1.4 MPa, where the ear's lateral load enters the rail; FE is higher in 15 of 22). Examples: upper far reach 1.21 vs 1.23 MPa, forearm 1.15 vs 1.19, stall down 2.44 vs 2.61 and 2.18 vs 2.29, forearm push-in 3.08 vs 3.25. The hand beams use the rasterised STL sections with the same shell/infill model and are used only for ranking and the TCP sag; all SFs come from the FE.
* **CalculiX vs scikit-fem** (same mesh, same loads, same orthotropic per-element material; upper arm +125, tets, stall down): maximum displacement 0.763098 vs 0.763098 mm (relative difference 7e-7), 99.9th percentile von Mises 6.86 vs 7.59 MPa (+11%, scikit-fem samples more quadrature points).
* **Mesh type** (original +125 upper arm STL as tets vs bricks): the same +125 upper arm (no ear) as 7 mm tets (2 mm at the holes) and as 1.8 mm bricks, stall down: rails 5.0 vs 3.1 MPa, yoke 7.6 vs 4.7 MPa, pocket end 3.8 vs 1.3 MPa (tets 1.3-1.6x higher in every region; hand beam for the rails 3.5 MPa). The coarse tets (7 mm elements, 4x the wall thickness) average the shell fraction over too much volume and overstate the shell stress; the bricks resolve the walls. The yoke-hole layer SF is 1.8 on the tets and 3.1 on the bricks at stall down (4.5 / 7.5 for the sustained far reach): the tet value is the conservative bound behind the MARGINAL verdict in row 7. A finer tet mesh was not affordable in the shared RAM budget.
* **PETG** (forearm, 1.8 mm): stresses identical (SF unchanged), rotation 23.7 vs 14.9 mrad (1.6x as the modulus ratio says). Keep PLA for the long plates (stiffness), PETG only next to hot servos.
* **Stress plots** are physically sensible (deck): bottom skin and yoke, not the pocket.

## 4. Stability (whole robot)

Free body: only external forces on robot + plate (gravity, inertia from MuJoCo, TCP contact, table normal and friction, hold-downs). Findings:

* The robot weight is only about 7 N and the plate 4.4 N (0.45 kg plywood), so the restoring moment is 0.55 N.m while the arm needs 7-30 N.m: nothing passes without hold-down.
* **Rear clamps do not work for the lift cases**: the base lifts about the rear edge when the TCP presses down onto the board (18 N at stall) or the leader is pulled up (20 N), and a clamp 20 mm from that edge has no lever.
* **Corner hold-downs work**: the plate corners are 230 mm from the tipping edge, so the peak pull per fastener is 6 N (operating, e7-e5 or AlphaZero), 112 N (blocked TCP), 150 N (collision stall), 102 N (human pushes with 30 N), 110 N (leader hand 30 N) and 269 N for a leader yank (90 N peak over 30 ms, an assumption): #8 wood screws (250 N) fail the yank, M4 T-nuts or inserts (600 N) pass with SF 2.0. A free plate lifts in 66% of the sampled e7-e5 moves (wrench model 64%; MuJoCo free-base simulation agrees with the wrench model within 2% on the screw pull in 8 of 8 worst samples).
* **Portable option:** one 18 mm plywood sheet (700 x 800 per robot, 800 x 800 shared by two robots facing each other) with 4 desk-edge C-clamps needs at most 106 N (123 N for two robots) per clamp against 500 N hand-tight; 2 rear clamps alone would need 4598 N.
* Capacities, friction and the 1.5 kg board are assumptions: pull-test the screws / clamps with a luggage scale (test plan 5).

Required pull per fastener (N) against capacity, or tipping SF when free-standing (final load set, details in `docs/ANTI_TIP.md` of PR #66 and `results/structural/stability/`; follower and leader, +140/+150, mu 0.3):

| case (target SF) | plate free | plate + 2 rear clamps (500 N) | plate + 4 corner #8 screws (250 N) | plate + 4 M4 inserts / T-nuts (600 N) | 600 x 600 sheet free | sheet + 4 corner screws (300 N) |
|---|---|---|---|---|---|---|
| follower static far reach (2) | SF 0.41 | 53 N | 6 N | 6 N | SF 9.1 | 0 N |
| follower operating dynamics, torque-capped (2) | SF 0.02 | 311 N | 28 N | 28 N | SF 0.43 | 0 N |
| follower blocked TCP / fault (1.5) | SF 0.00 | 596 N (FAIL) | 53-112 N | 53-112 N | SF 0.04 | 29 N |
| follower collision stall (2) | SF 0.00 | 801 N (FAIL) | 72-150 N | 72-150 N | SF 0.04 | 43 N |
| leader static (2) | SF 0.51 | 37 N | 5 N | 5 N | SF 11 | 0 N |
| leader 20-30 N hand pull (2) | SF 0.00 | 772 N (FAIL) | 68-110 N | 68-110 N | SF 0.12 | 20 N |
| leader yank (90 N peak, 30 ms, assumed) | - | - | 269 N (FAIL vs 250) | 269 N (SF 2.0 on the 306 N peak) | - | - |
| verdict | FAIL | FAIL | PASS except the yank | **PASS (recommended)** | FAIL | PASS |

Two robots facing each other on one 900 x 600 x 18 mm sheet (5.8 kg + 1.5 kg board and clock): free-standing SF 0.55-0.93 (FAIL), 2 rear clamps need 679 N (FAIL), 4 end clamps or 4 corner screws per robot pass (<= 38 N per fastener). Portable: one 18 mm sheet (700 x 800 per robot, 800 x 800 for two) with 4 desk-edge C-clamps needs at most 106 N (123 N) per clamp against 500 N hand-tight. Plate stiffness with corner screws: worst stall tilt 0.06 deg (0.7 mm at the TCP), plate bending stress 1.6 MPa.

## 5. TCP budget, backlash and the spring

* Per-joint TCP lever at the far square: pan 0.53-0.71 m, lift 0.51 m, elbow 0.32 m, wrist 0.16 m. +-0.5 deg per joint gives 5.8 + 4.4 + 2.8 + 1.4 = about 13 mm worst case, 7 mm RSS; the pan joint carries no gravity load, so its lash is random. Encoder: 12-bit, +-0.044 deg, 1.2 mm.
* The elbow torque is -0.85 to -0.97 N.m at all 128 poses and the shoulder -0.05 to -1.05 N.m (at d = 100 mm, one sign at all 128 poses): the gear lash is always taken up on the same side, so lift and elbow lash is a calibratable offset. The wrist torque is about 0 (gripper vertical), but its lever is only 0.16 m.
* Link sag (hand beams, 60 g king, spring on): 1.8 mm at the nearest square, 3.3 mm at the far corner, repeatable.
* Spring sign-flip study (`structural/spring_signfix.py`, `results/structural/spring_signfix.json`): pretension or a shorter free length makes the net torque one-sided but drives it towards zero (|tau| < 0.15 N.m at 12-80 poses), i.e. no defined lash side either; the only clean fix is the layout rule `pan axis >= max(100 mm, border + 50 mm)` (`results/structural/spring_d_sweep.json`).

## 6. Creep, fatigue and heat

* PLA 1-year creep rupture is about 35% of the short-term strength at 23 C (15.7 MPa) and about 20% at 45 C (9 MPa); the sustained stresses are 1.2-1.8 MPa in the plates and 2.7 MPa in the spring post, so creep of the plates is not an issue; the **ear root** (sharp corner, 3 MPa hot spot) and the **splice preload** (about 50% lost to relaxation within weeks) are the creep items. Static sag from creep of the links: below 10% of the elastic 3.3 mm over a year at these stress levels.
* Fatigue: a pick-and-place cycle swings the shoulder torque by <= 1.2 N.m (stress amplitude <= 2.5 MPa, 1e6 cycles allowable about 13.5 MPa): not an issue.
* Heat: a servo case reaches 60-70 C near stall, PLA softens at 55-60 C; the shoulder servo holds about 45% of stall continuously with the spring. The pocket walls and horn prongs touch the servo: **log the servo temperature and the pocket-wall temperature in the test plan**; with PLA as the only material the wall must stay below 45 C (T7): a failed T7 stops the arm, it is not fixed by another plastic.

## 7. Recommendations

1. **Hold the base down at 4 corners** (plate: #8 wood screws into a 18 mm board or M4 inserts; or screw the plate into a large plywood sheet that carries the board and is itself screwed or clamped at four points). This is the only change that makes the robot stable.
2. **Pan axis >= 100 mm from the board edge** (113 mm for a 41-51 mm border): fixes the shoulder torque sign flips and the -58 deg soft limit.
3. **Spring ear:** gusset or fillet R >= 3 mm at the root and 6 perimeters (done in the print kit's branch `print-kit-split`, see 3.2); keep the spring below 45 N; or replace the printed ear by an eye bolt through the rail.
4. **Leader (archived; the leader stays stock):** print the horn-end piece of each link standing on its cheek face (done in print-kit-fixes: forearm layer SF 2.8-3.5 at 20 N, upper arm 1.4-1.8 at 20 N and 2.8 at 10 N), and cap the hand force on the leader at about 10 N (stop or soft handle); PETG does not help (same stress).
5. **Splice:** use the bearing version (3 mm reamed dowel pins, print-kit-fixes): bearing SF >= 14.7, no slip; ream to zero slop, re-torque the M3 clamp bolts after 1 h and 1 week.
6. Do **not** command the IK player's accelerations as written: the servos cannot deliver them (9 N.m needed at the shoulder).
7. Measure the servo backlash before accepting the placement budget (pan first).

## 8. Physical test plan (one print, one afternoon)

Predictions below come from the FE / hand beams so the test is a comparison, not a pass/fail guess.

1. **Print one link (the forearm, 70 g) and clamp it at the horn end**; hang 0.5, 1.0, 2.0 kg at the pocket centre (x = L - 30 mm) and read the tip deflection with a dial gauge. Prediction per 10 N at the pocket: forearm 0.99 mm, upper arm 0.69 mm, max shell stress 2.4 / 1.9 MPa; PETG 1.6x. A deviation above 25% means the infill model (E_core = 0.2 E) needs recalibration.
2. **Horn-screw / horn torque test:** screw the horn to the printed yoke and hang 1.5 kg at 0.2 m (2.94 N.m = stall) for 10 min: no creaking, no rotation of the horn, no cracks around the 4 holes.
3. **Servo stall with the arm blocked:** command the lift servo to stall against a fixed stop with the arm at the far pose (current-limited), watch the links for cracks, record the servo current and case temperature.
4. **Spring:** weigh the spring rate (hang masses: 0.302 N/mm expected, the Amazon spring has no published rate) and run 24 h at the hard-stop length 173 mm (31 N) with the ear: no creep of the ear, no crack at the root.
5. **Base:** screw the plate with 4 corner screws, pull the TCP with a 50 N spring scale up and sideways: no lift-off; then try the 2 rear clamps to see them fail (should lift at about 15-20 N).
6. **Backlash and repeatability:** a dial indicator at the TCP, drive each joint +-2 deg and read the deadband; place at all 64 squares twice with the king and measure with a ruler/camera; compare with the 13 mm / 7 mm budget.
7. **Thermal:** thermocouple on the shoulder pocket wall and servo case during 20 min of pick-and-place at full speed; STOP AT 45 C: the pocket wall must stay below 45 C (T7, hard gate; PLA only).
8. **Splice (if built):** hang 2 kg at the pocket of the assembled link, re-torque after 24 h, measure the sag change and any rattle; apply +-5 N and read the dial gauge for slip.

## 9. Backlash measurement procedure (for the user on the real arm)

Never run this without the user at the arm (repo rule). Needs: a dial indicator (0.01 mm) on a magnetic base fixed to the table (or a ruler and a phone camera, +-0.5 mm), a spring scale (5-10 N), a pencil. The base must be screwed down. Each joint is tested at the far pose (pan 0, lift 72, elbow -68, wrist 25 deg, spring fitted) so the levers match the budget (pan 0.71 m, lift 0.51 m, elbow 0.32 m, wrist 0.16 m).

A. **Free play with torque off (gear train, horn and printed parts).** For joint J: torque disabled, gauge touching the gripper tip in the direction of J's motion, `lever_mm` = distance from J's axis to the gauge contact. Pull the tip with the spring scale to +5 N, back to 0, to -5 N, back to 0, reading the gauge at 0, +-1, +-2, +-5 N, three cycles. The jump of the reading around 0 N (the plateau where force changes but the tip does not move) is the **lash**; the slope outside is elastic compliance (compare with the FE: forearm 1 mm per 10 N at the pocket).
B. **Torque-on deadband and repeatability.** Torque enabled, lowest speed: command J to the target angle theta0 from below (approach from at least 5 deg away), wait 2 s, read the gauge; then from above; 5 times each, alternating. Record `joint,approach,dial_mm,lever_mm` in a CSV (`approach` = up or down).
C. **Pan joint:** read tangentially (the gauge perpendicular to the arm plane at the tip); it has no gravity preload, so expect the largest, random play.
D. **Placement check:** move to each of the 4 board corners and the centre, 2 times each, from two directions, mark the touch point with a pencil (or read the camera): the spread is the real placement error to compare with 13 mm worst case / 7 mm RSS.
E. **Analysis:** `python src/robot/analysis/structural/backlash_analyze.py readings.csv` prints the lash per joint in mm and degrees, the repeatability, and the worst-case and RSS TCP error at the far square.
F. **Accept** if the far-square RSS is below about 5 mm. If not: approach every target from the same side (software), raise the shoulder-spring preload only where the sign stays one-sided (see section 5), or use the pan servo at the lower-lash end of its range; record the numbers in `RESULTS.md`.

## 11. Printed base and pan-servo mount under the overturning moment (issue #61, red-team finding 4)

Stock `Base_SO101` (printed standing on a side face: the build direction is the base's forward x axis; footprint 87 x 110 mm, pan axis 38.8 mm from the rear edge), CalculiX with 2.4 mm bricks (coarse: hot spots are rigid-load artefacts, treat the values as lower bounds on stress). Moment about the base's y axis (fore/aft tipping) and x axis (side), work-set 9 N.m and envelope 29 N.m (the envelope is excluded by the software rule), applied as a rigid distribution on the lining of the pan-servo pocket (389 nodes). Two support variants: all 4 round 5.2 mm holes of the stock base fixed (bolt-only load path), or only the 2 rear holes (the kit assumes 2 x M5 behind the axis; the real slots / ears / 4-bolt adapter are pending from the print kit, so the stock holes stand in). Layer SF = 1 / sqrt((sigma_n/15)^2 + (tau/9)^2), in-plane SF = 45 MPa / max principal.

| load | region | in-plane SF | layer SF (target 2) | verdict |
|---|---|---|---|---|
| work-set 9 N.m, any direction | servo pocket walls | 7.3-19 | 3.1-5.6 | PASS |
| work-set 9 N.m | body | 9.2-17 | 4.9-6.9 | PASS |
| work-set 9 N.m, 4 holes fixed | hole ears | 12-15 | 4.5-6.7 | PASS |
| work-set 9 N.m, 2 rear holes only (y = +-31.8 mm) | hole ears | 4.5-4.6 (fore/aft), 12-13 (side) | **1.3-1.5** (fore/aft), 4.3-4.9 (side) | **FAIL fore/aft**: add the front pair or an adapter |
| envelope 29 N.m | pocket / body | 2.3-6 / 2.8-5.3 | **1.0-1.7** / 1.5-2.2 | FAIL (the envelope is software-excluded: no TCP above 250 mm outside transit) |
| envelope 29 N.m, 4 holes | hole ears | 3.9-4.6 | 1.4-2.1 | FAIL / marginal |

* **Pan servo bearing:** Feetech does not publish a radial / axial load or overturning rating for the STS3215 output bearing, so this is PENDING a measurement. At 9 N.m the bearing pair sees roughly M / span: for an assumed 20 mm span, 450 N radial. Test: with the base screwed down and the arm straight out, hang 3 kg at 0.3 m from the shoulder (9 N.m about the pan bearing) for 10 min and read the tip play with a dial gauge before and after; any permanent play means the bearing is overloaded.
* **Correction (PR #119): the stock base has no mounting slots or holes** (the 5 x 8.7 mm diamonds are lightening vents), so the 4 round stand-in holes above never existed; the load path from the base to the plate is the printed base capture frame, checked in `docs/ANTI_TIP.md` ("CORRECTION") and `src/robot/analysis/structural/base_frame_check.py`. The pocket / body numbers below remain valid for the pan-servo mount.
* **Conclusion (to be redone with the real slot positions):** the pocket and body carry the work-set moment with layer SF >= 3.1; the bolt path must spread the pull over at least 4 holes (fore/aft ears of a 2-hole rear mount have layer SF 1.3-1.5 at 9 N.m because the pull acts across the layers of the standing-printed base).

## 12. Reproduce

Code: `src/robot/analysis/structural/` (README there). Raw results: `results/structural/`. Deck: `cd results/structural/feh && feh --caption-path captions --draw-filename --scale-down --auto-zoom --image-bg black -g 2300x1450 [0-9]*.png`. Heavy runs go through `dibs` (3-4.5 GB each for the 1.5-1.8 mm brick meshes). Related: arm choice and layout rule `src/robot/arms/VERIFICATION.md`, print kit `hardware/so101_extended_print/README.md`.


## 12. New octagon spring pins (PR #115 / hardware agent, PR #119)

The #53 FE was run for the old 12 mm diamond pins; #115 replaced both pins with 6.0 mm A/F octagons (11 mm collar, 12 mm flange, 4.0 mm hook gap). Re-run (PLA allowables as in the rest of this document, voxel bricks, `src/robot/analysis/structural/bracket.py --vox 1.8 --tag octpin` and `run_fe.py --link upper --spring-stl`; results `results/structural/fe/bracket_e140_150_octpin.json`, `upper_e140_150_{mat,w4}_ASA_TDS.json` for the new upper-arm ear STL):
* **Shoulder bracket with the new base pin and strut** (same 11 load cases): spring post and strut 2.3 MPa, in-plane SF 19 and layer SF 28-34 at working load and at the +100 deg hard stop (old pin: 2.7 MPa, SF 16 / 11); pan flange layer SF >= 3.4 (stall down), body and servo pocket >= 3.6 (stall down, as before); the 100 N overload design case still fails (pan flange layer SF 1.1), so keep the spring below about 45 N (the CREEYA spring peaks at 27.5 N in the working range and 36.7 N at the hard stop, `results/structural/spring_window.json`).
* **Upper arm with the new ear and pin** (ASA, 2.4 mm bricks): the ear root lies in the "transitions" region: sustained SF 15.6, transient 8.8 at baseline settings (targets 3 / 2).
* The pin itself (6 mm A/F, a small cross-section) is covered by the hand calculation of `hardware/so101_extended_print/README.md` (SF 3.0 across layers at 31.7 N, 2.0 at a 40 N jam); the bricks here are 1.8-2.4 mm, too coarse to resolve a 6 mm pin's own bending, so that hand calculation stays the pin's evidence. A printed test (T5, 24 h at 173 mm) is the check.
