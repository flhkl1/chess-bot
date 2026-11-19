# User checklist: print, build, test, calibrate, bring up the long follower

One list, in order. Everything here is done by you at the printer, the bench and the robot; agents only prepare files and never command the real arm
(`AGENTS.md`). Written 2026-11-18 by the hardware agent for issues #4, #5, #6, #8, #20, #32, #35, #61, #71. **Nothing in the kit has been test-printed or measured yet**:
every number below is a prediction to compare against, not a result. Tick the boxes as you go and post the numbers you measure on the issue named in each step.

Companion pages (read, do not copy): [`hardware/so101_extended_print/PRINT_DAY.md`](../hardware/so101_extended_print/PRINT_DAY.md),
[`PRINT_SETTINGS.md`](../hardware/so101_extended_print/PRINT_SETTINGS.md), [`ASSEMBLY.md`](../hardware/so101_extended_print/ASSEMBLY.md),
[`VERIFY.md`](../hardware/so101_extended_print/VERIFY.md), [`MATERIALS.md`](../hardware/so101_extended_print/MATERIALS.md),
[`docs/ANTI_TIP.md`](ANTI_TIP.md) (PR #66), [`docs/STRUCTURAL_VERIFICATION.md`](STRUCTURAL_VERIFICATION.md), [`docs/LEADER_STOCK.md`](LEADER_STOCK.md),
[`docs/board_geometry.md`](board_geometry.md), [`src/pieces/camera/README.md`](../src/pieces/camera/README.md).

## 0. Decided: ASA on the Bambu X1C (user, 2026-11-18). One thing to confirm before print day

- [ ] **Email Supernode (supernode@lists.berkeley.edu, draft in `hardware/so101_extended_print/SUPERNODE.md`) and get a yes that ASA may be printed on the X1C**: ASA gives off styrene fumes and the site does not state a policy. Also ask whether the X1C chamber is vented/filtered, whether you may bring your own ASA spool and whether a print may run unattended. Until you have the yes, print only the PLA fallback files.

## 0b. The choices behind it (for reference)

| Decision | Recommendation | Why (details in `MATERIALS.md`) |
| --- | --- | --- |
| Material for the two long links, the shoulder bracket and the base capture frame | **ASA on the Bambu X1C** (door closed, 5 mm brim on the long parts: already in the 3MFs). PLA fallback set for bring-up: log the pocket-wall temperature (T7) and **reprint in ASA if it exceeds 50 C** | PLA softens at 54 C (HDT) and the servo cases reach 60-70 C: the upper-arm yoke fails the sustained check at a 55 C wall in PLA (index 1.6, target 3), ASA passes (3.4). ASA costs only +0.4 mm of sag vs PLA. PAHT-CF is stiffest (sag 2.7 mm) but needs drying at 80 C and care |
| Printer | **X1C** for the one-piece links (neither one-piece link fits the MK3S+); the MK3S+ only for the two-piece links in PLA or PETG | open-frame MK3S+ cannot print ASA/ABS/CF-nylon without warping |
| Supernode policy on ASA/ABS fumes | **Ask before you go** (supernode@lists.berkeley.edu, draft in `SUPERNODE.md`; add: "may I bring my own ASA spool? is the X1C's enclosed chamber vented?") | the policy is not stated on their site |

**Without Supernode's yes: print the PLA fallback set** (both printers) for bring-up, run T7 (temperature) and reprint the two links and the bracket in ASA if the wall exceeds 50 C.
The 3MF projects (with the per-region infill already set as modifier volumes) are in `hardware/so101_extended_print/slicer/bambu_x1c_projects/<PLA|ASA|PAHT-CF>/` (X1C, open in Bambu Studio)
and `slicer/prusa_mk3s_projects/<PLA|PETG>/` (MK3S+, open in PrusaSlicer); see section 2.

## 1. Buy (all links are plain Amazon product URLs, no affiliate tags; each was fetched on 2026-11-18 and resolves to the named product; stock and price are not guaranteed)

| Item | Qty | Link | Note |
| --- | --- | --- | --- |
| **ASA filament, 1.75 mm, 1 kg: Bambu Lab ASA** (the grade whose data sheet the material study used; white; other colours exist on the same listing family) | 1 spool (the follower prints need about 340 g) | https://www.amazon.com/dp/B0HP64Z61P | dry it 8 h at 80 C before printing (Bambu ASA data sheet). Alternative grade (same ASA class, data sheet not used in our study): Polymaker ASA, https://www.amazon.com/dp/B09DKPYYBP |
| PLA filament, 1.75 mm, 1 kg (Bambu Lab PLA) | 1 | https://www.amazon.com/dp/B0C4GBJCSV | gauges, wrist mount, the PLA fallback prints |
| Optional: PETG HF (Bambu Lab) | 1 | https://www.amazon.com/dp/B0D9Q1RQ55 | for the MK3S+ two-piece route if you want more heat margin than PLA; the long links are twice as soft in PETG (sag 7 mm): use it only for the bracket and the frame |
| Optional: PAHT-CF (Bambu Lab, 1.75 mm) | 1 | https://www.amazon.com/dp/B0HP5VTQ39 | stiffest and hottest option (sag 2.7 mm, HDT 170 C); needs 80 C / 8-12 h drying (a 70 C filament dryer is slower, a kitchen oven at 80 C with a thermometer works), 260-290 C nozzle, 80-100 C bed, PVP glue; the Supernode X1C has the hardened-steel nozzle that carbon fibre needs |
| Spring: CREEYA 22-piece extension spring assortment, use the **1.2 x 12 x 70 mm** springs | 1 box | https://www.amazon.com/dp/B0D1N3DKYJ | chosen in #104 / PR #115 (the old 12 mm pin did not fit it; the new pins are octagons). Measure it (T4) before assembly |
| Plywood 12 mm Baltic birch, 12 x 12 in, for the 250 x 250 plate | 1 | https://www.amazon.com/12mm-Baltic-Birch-Plywood-Sheets/dp/B07NQQNS7B | cut to 250 x 250; or the 18 mm sheet for the portable variant (see ANTI_TIP.md) |
| Hold-downs to a FIXED solid workbench: M4 bolts (40 mm), O12 washers, nuts or underside-flange M4 T-nuts, 4 corner sets; **M5 x 40 bolts, washers and M5 T-nuts (flange under the plate) for the hybrid ring: 4 clamp bolts + 2 front locating bolts** | 4 + 6 | https://www.amazon.com/Screws-Assortment-Stainless-Washers-Combination/dp/B0F3XV8NYZ (M5 set; the M4 set is any stainless bolt-nut-washer assortment) | never #8 wood screws, never a T-nut flange on top (ANTI_TIP.md). **If the capture frame is used (section 2), M5 x 30 bolts go through the frame lugs instead of the base** |
| 12 V, 5 A, 5.5 x 2.1 mm DC supply (follower only; check you have it) | 1 | https://www.amazon.com/12V-5A-Universal-100-240V-Converter/dp/B0C464B3MH | leader keeps its 5 V supply |
| 3-pin STS3215 cables, +300 mm (elbow, wrist-flex) | 2 + 1 | no confirmed listing (`BOM.md`): buy from the servo seller or crimp | measure after dry-fitting |
| Splice hardware for the two-piece links only: 3 mm x 24 mm dowel pins, M3 x 20 screws, M3 nyloc nuts, 3.0 mm drill bit, pin vise | per `BOM.md` | links in `BOM.md` | skip for the one-piece links |
| **ALTERNATIVE only: 304 stainless flat bar, 4 x 20 mm, 2 pieces of 330 mm** (cut into four 44 mm toe clamps for the hybrid base hold-down, `docs/ANTI_TIP.md`; a hacksaw and a 5.5 mm drill) | 1 pack | https://www.amazon.com/dp/B07MVSX7GL (2 pcs 4 x 20 x 330 mm; found by search, the link returned HTTP 200 but the page title could not be read by our fetch, check it) | any 304 or mild steel flat bar 4 x 20 mm is equivalent |
| **1 mm self-adhesive EPDM foam strip, 10 mm wide** (goes under the base capture frame's lips: takes the 0.3 mm gap out; red team 2) | 1 roll | https://www.amazon.com/dp/B0D87CNS3Z (found by search, EPDM 10 mm x 1 mm x 30 m; the page returned HTTP 200 but its title could not be read by our fetch, check it) | any 1 mm closed-cell foam strip works |
| **Cork-rubber non-slip sheet, 12 x 12 in (under the base: mu >= 0.5)**: Rockler adhesive-backed rubberized cork liners, 2-pack | 1 | https://www.amazon.com/clp/B0GYQSWPLL (found by search under that title; the link returned HTTP 200 but its page content could not be read by our fetch afterwards, check the title and thickness) | any 2-3 mm cork-rubber sheet works; the adhesive side goes on the base's underside, or use it loose |
| **Your two C-clamps (you own them)**: need a jaw opening of at least 60-75 mm and a throat of at least 45-50 mm, steel or cast frame, pads up to 24 mm | 2 | - | tell us the size, throat depth, max opening and the table edge (see ANTI_TIP.md) |
| Test tools: luggage scale or spring scale to 10 kg, bathroom scale, dial indicator 0.01 mm on a magnetic base (or ruler + phone camera), digital thermometer with a thermocouple probe (type K) or an IR thermometer, 1 kg bag of sugar, 2 kg weight, calipers, stopwatch | | any | used in section 4 |
| Calibration: the ChArUco sheet printed at 100% (`calib/charuco_7x5_30mm_letter.pdf`), calipers | | | sections 6 and 7 |

## 2. Print (Supernode, 246 Cory Hall; bed limits: X1C 256 x 256 mm, MK3S+ 250 x 210 mm: every file below was checked against them)

**The slicer projects were sliced by the Orca and PrusaSlicer command lines (no errors) but nobody has opened them in the Bambu Studio or PrusaSlicer GUI.** Open every project you will print in Bambu Studio (X1C) or PrusaSlicer (MK3S+) **before print day** and check that the part sits on the plate, the "span stiffness" modifier box covers the long span (object list: right-click it to see or delete it), supports look sane (tree supports under the ear and pockets only) and, for ASA, the filament is Bambu ASA with a 5 mm brim; if a file does not load, import the STL from `hardware/so101_extended_print/stl/` and apply `PRINT_SETTINGS.md`. Then check the three things in the "check" column, slice, print. Times and grams are the slicer's estimates (listed in `slicer/projects_estimates.json`), not measured.

| Order | Part | Printer | Project file | Settings already in the file | Check |
| --- | --- | --- | --- | --- | --- |
| 1 | Fit gauges (print in ASA too: ASA shrinks more than PLA) | X1C | `bambu_x1c_projects/PLA/0_fit_gauges.3mf` | 0.2 mm, PLA | an STS3215 enters `Gauge_0` snug (firm hand pressure, no rattle); else XY hole compensation +-0.05..0.10 mm (`PRINT_SETTINGS.md`). **ASA shrinks more than PLA: print the gauges in the material you use for the links and check again** |
| 2 | **Forearm +150 (one-piece): print this FIRST as the warp test** (shortest long plate, 3.5-4 h; if the 281 mm corners lift or the layers split, stop: fix the enclosure/brim/drying or switch to the PLA fallback before the 282 mm upper arm) | X1C | `bambu_x1c_projects/<mat>/1_forearm_plus150.3mf` | 40% infill over the long span (modifier volume), 5 mm brim (ASA) | no corner lift; no layer splitting; pockets and horn holes clean |
| 3 | Upper arm +140 (one-piece, spring ear) | X1C | `bambu_x1c_projects/<mat>/1_upper_arm_plus140.3mf` | 40% infill over the long span by a modifier volume (stiffness, `MATERIALS.md` section 4), 5 walls, tree supports 45 deg, 5 mm brim (ASA) | stay for the first layers; no warping at the 282 mm corners; pockets and horn holes clean; the octagon pin is not stringy |
| 4 | Shoulder bracket with the spring strut (replaces the stock `Rotation_Pitch`) | X1C | `bambu_x1c_projects/<mat>/1_shoulder_bracket_springpost.3mf` | 5 walls | strut lies in the layers; this part holds the shoulder servo continuously, so it is the one that most needs the heat-resistant material |
| 5 | **Base hold-down, DEFAULT: your two C-clamps on the base's rear side ears, with two printed shoes** (PROVISIONAL until test T11 passes; analysis and the diagram of where the clamps go: `docs/ANTI_TIP.md` "DEFAULT base hold-down", `hardware/so101_extended_print/drawings/cclamp_layout.png`) | X1C or MK3S+ | `.../8_cclamp_shoes.3mf` (two shoes, 15 g each, lying flat, 6 walls, 100% infill) | printed in ASA | the shoe's plate stays outside the bracket sweep (r >= 52 mm, already cut); dry-fit with the clamp |
| 5b | **Alternative if your clamps are too small or the table edge does not allow it: hybrid ring + 4 stainless toe clamps** (the earlier all-printed frame FAILED its FE and is withdrawn) | X1C or MK3S+ | `.../7_base_ring_hybrid.3mf` (176 x 135 x 17.8 mm, 51 g ASA) | no lips; four elongated clamp lugs + two front locating lugs | the stock base drops into the ring with 0.3 mm clearance; the four 304 stainless bars are cut and drilled as in section 3b |
| 6 | Wrist camera mount | X1C | `bambu_x1c_projects/PLA/2_wrist_camera_mount.3mf` (or the old `slicer/bambu_x1c/2_wrist_camera_mount.3mf`) | PLA | default print |
| 7 | Slim tapered fingertips (optional: only if the IK agent's re-run of the grasp sweep shows the clearance gain matters for your board; it helps on boards below about 50 mm squares and on pawns beside kings and queens, not at 57 mm) | X1C or MK3S+ | `hardware/so101_extended_print/stl/fingertips/*_slim.stl` (PR #118, `FINGERTIPS.md`; not yet in a slicer project) | replace the stock `Moving_Jaw_SO101` and `Wrist_Roll_Follower_SO101`; ASA or PETG, 6 perimeters, solid infill in the trimmed zone | pad faces, opening range and screw holes are unchanged: dry-fit one servo and the gripper before anything else |

**MK3S+ instead (two-piece links, PLA or PETG only):** `prusa_mk3s_projects/<PLA|PETG>/6_split_upper_A, _B, _plates` and `6_split_forearm_A, _B, _plates`, plus the splice hardware and the reaming/re-torque steps in `ASSEMBLY.md` (section "Two-piece links"). Each piece fits 250 x 210 straight.

At the printer, every time: clean the plate, check the filament type in the slicer matches the spool, door closed for ASA/PAHT-CF (open or lid off for PLA), take a photo of the plate before you leave, take everything with you (nothing may stay on tables overnight).

## 3. Assemble (order in `ASSEMBLY.md`; the spring steps changed in PR #115)

- [ ] Dry-fit one servo in every pocket; clean supports out of pockets and holes. Re-run the gauge check if you changed material.
- [ ] Follow `ASSEMBLY.md` "Order of operations" 1-7 (swap links, cables with slack in the whole range, wrist camera).
- [ ] **Measure the spring first (T4), then hook it** (7.0 mm drill bit must pass through both hooks; octagon pins; README section 3).
- [ ] **Base hold-down, DEFAULT (PROVISIONAL until T11):** put the base directly on the table (or on the plate **only if the plate is inside the clamp jaw too**), rear edge within about 10 mm of the table's rear edge, a cork-rubber mat under the base, a 1 mm EPDM foam strip on each rear side ear top. **One C-clamp on each rear side ear, left and right (never both on one side, never over the printed ring):** shoe on the ear (plate edge toward the base, leg outward), the clamp pad centred on the shoe's pad seat (12 mm from its inner edge, i.e. 59.5 mm to the side of the pan axis), the lower jaw under the table. Tighten each clamp to **80 kgf on a bathroom scale** (put the scale on a table at the same height, shoe on the scale, clamp over scale and table edge, read it) and re-check after 10 minutes; 35 kgf only covers the working set. Check the throat and opening beforehand: opening >= 60-75 mm, throat >= 45-50 mm. Keep the keep-out in mind: nothing of the clamp may be inside r = 51 mm of the pan axis above the base top. Then T11. The TCP <= 250 mm rule stays as the second layer.
- [ ] **3b. Alternative (steel toe clamps):** make the four toe clamps (cut four 44 mm pieces of the 4 x 20 mm bar, drill a 5.5 mm hole 24 mm from one end (the heel end), deburr, round the tip end). Seat the base in the ring (0.3 mm clearance, with the 1 mm foam strip on the flange top under each clamp tip). Rear clamps: the bolt in the lug at (+-35, -26) mm, the tip toward the flange (+z); side clamps: the bolt in the lug at (+-64, 28) mm, the tip toward the base (inward); the heel end rests on the far end of the elongated lug; M5 x 40 through the bar, the lug and the plate, T-nut flange under the plate; tighten snug (the foam compresses to the 0.3 mm gap). Coordinates are in the base frame (pan axis at x = 0, z = 45.2 mm). Bolt the two front lugs (+-40, 76) as locators. Never rely on a loose board.
- [ ] Leader: **nothing changes**, stock links and clamping (`docs/LEADER_STOCK.md`).
- [ ] Set the software limits: shoulder_lift never below -57 deg in the model frame (the clip in `teleop_long.py` is at -58 deg; the spring post is at -60 deg).

## 4. Physical tests (issue #71, #61, #79). 5-30 minutes each, except T5 (24 h). Post every measured number on the issue named

Record each result as: test, date, measured value, predicted value, pass/fail, one photo. Predictions are the FE or hand numbers in `docs/STRUCTURAL_VERIFICATION.md` section 8 and `MATERIALS.md`,
scaled to the material you printed (stiffness scales with 1/E: PLA x1.19 of the doc's 3200 MPa figures, ASA x1.30, PAHT-CF x0.86, PETG x2.2).

**T1. Link deflection (the stiffness model) -- #71.** Needs: the printed forearm (or the upper arm), a bench clamp, a dial indicator, 0.5 / 1 / 2 kg weights.
1. Clamp the link at its horn end (the end with the four horn holes) horizontally on its flat face, so it is a cantilever with the load in the arm plane.
2. Hang 0.5, 1.0 and 2.0 kg at the centre of the servo pocket at the far end (30 mm from the end), the dial indicator on the same point; read the added deflection for each load, twice.
3. Predictions per 10 N at the pocket (doc, PLA, E 3200): forearm 0.99 mm, upper arm 0.69 mm; **times 1.19 for Bambu PLA, 1.30 for ASA, 0.86 for PAHT-CF**. Pass: within +-25%. A larger error means the infill model needs recalibration: report the numbers, do not just reprint.

**T2. Horn / yoke torque -- #71.** Screw the horn to the yoke (four holes), hang 1.5 kg at 0.2 m from the axis (2.94 N.m = servo stall) for 10 minutes. Pass: no creaking, no rotation of the horn, no cracks around the four holes (look with a phone torch). Repeat with the wrist flex servo end.

**T3. Servo stall with the arm blocked -- #71.** Only after the arm runs under `teleop_long.py` (section 7, stage 3). With the person at the robot and the E-stop in reach, push the follower's gripper against a fixed stop at the far pose while moving the leader beyond it (the servos are current-limited); hold 5 s, three times. Watch the links for cracks, note the shoulder servo current and case temperature. Do not do this before T1, T2 pass.

**T4. Spring rate (and the window) -- #104, #32.** 1 kg bag, ruler. Free length (outside to outside), hang 1 kg, read the extension, stretch to 180 mm and release (must return within 1 mm).
Expected extension for 0.33-0.37 N/mm: about 27-30 mm. **Accept 0.28-0.42 N/mm** (README section 3). The hardware agent re-ran the shoulder torque model for this window (`results/structural/spring_window.json`): at 0.37 N/mm with the pull starting at 73.8 mm the peak shoulder torque at the far corner is 1.13 N.m (1.32 at the kit's 0.302), the peak spring force over the working range 27.5 N (23.6), at the hard stop 36.7 N (the ear is rated 40 N): **no change of free length is needed**. Above about 0.40 N/mm the hard-stop force passes 40 N: add the non-stretch cord (README) or choose the 80 mm spring.

**T5. Creep at the hard stop (24 h) -- #71.** Hook the spring with the pins at the hard-stop length 173 mm (31-37 N). Leave 24 h at room temperature. Pass: no creep of the ear or the bracket pin, no crack at the ear root (inspect with a torch before and after, photograph both), and the pin-to-pin distance changes by less than 0.5 mm. Then re-check the splice torque if you built the two-piece version (`ASSEMBLY.md`).

**T6. Pan bearing hang test -- #79.** The pan servo bearing has no vendor rating. Screw the base down, hang 3 kg at 0.3 m from the pan axis (about 9 N.m) on a rope for 10 minutes with the servo unpowered; dial gauge on the shoulder bracket before and after. Pass: less than 0.2 mm of permanent movement, no grinding when you turn the pan by hand afterwards.

**T7. Temperature log (the heat gate) -- #32, #71.** A type-K thermocouple (or IR thermometer) taped with Kapton on (a) the shoulder-lift servo case and (b) the printed pocket wall next to it (inner surface of the bracket pocket), plus the elbow servo likewise. Run 20 minutes of `teleop_long.py` live pick-and-place at working speed (stage 3), logging each probe every 60 s, and once more holding the far pose for 5 minutes. **Gate: the pocket wall must stay at or below 50 C** (PLA softens at 54 C, HDT 1.8 MPa). If it exceeds 50 C and you printed PLA, reprint the two links and the bracket in ASA (`MATERIALS.md`). Post the log on #71.

**T8. Backlash (the placement budget) -- #71.** The procedure is `docs/STRUCTURAL_VERIFICATION.md` section 9 (dial indicator at the TCP, torque-off lash at +-1, +-2, +-5 N, then torque-on deadband approached from both sides). Moving the arm to its target angles is done with the leader through `teleop_long.py` (stage 3), never with any other script; analyse with `src/robot/analysis/structural/backlash_analyze.py`. The budget on paper is 13 mm worst case, 7 mm RSS (pan dominates).

**T9. Splice (only if you print the two-piece links) -- #71.** Hang 2 kg at the pocket of the assembled link, re-torque the M3 bolts after 1 h and after 24 h, measure the sag change and rattle, apply +-5 N and read slip on the dial gauge. The dowel holes must be reamed to 3.0 mm through the whole stack (`ASSEMBLY.md`).

**T11. Base hold-down pull test (the PHYSICAL GATE: required before the arm runs unattended; the hold-down is PROVISIONAL until it passes) -- #61.** Default: two C-clamps on the rear side ears with the shoes at 80 kgf each, the cork-rubber mat under the base. (Alternative: the hybrid ring with the four stainless clamps and the foam strip under the tips.) Pull the base's rear edge **up** with the luggage scale to 40 kgf (about 390 N) with the pan servo unpowered, a dial indicator on the base: read the lift (must be under 0.3 mm: this is the placement error the gap would cause), hold 10 minutes and read the creep. Pass: no cracks in the ring or the clamp lugs (look with a torch), no permanent bend of a clamp, lift < 0.3 mm. The predicted worst clamp force at 40 kgf at the rear edge is far below the envelope design value (324 N per side clamp at 29.2 N.m), so also pull a side corner of the base up to 40 kgf. If a lug cracks, stop and report on #61. The envelope (29 N.m, the arm upright at stall) is NOT covered by the frame: the IK runner must keep the TCP at or below 250 mm above the plate outside transit (`docs/ANTI_TIP.md`).

**T10. Anti-tip tests (luggage scale and bathroom scale, 5 minutes each) -- #61.** From `docs/ANTI_TIP.md` "Additional tests": plate pulled up at its far edge to 15 kgf on the bench (no creep); one fastener pulled to 40 kgf (flange under the board); with the arm in the compact rest pose pull the TCP sideways to 30 N: nothing lifts or slides. If you use the portable platform instead: feet friction mu >= 0.8 (horizontal pull at foot height / weight), the desk's slide force / weight >= 0.3 and its mass >= 15 kg, clamps >= 200 N on the bathroom scale.

## 5. Does our board fit? (#5)

Our set is Amazon B07LF51GRC; its listing does not give usable dimensions, so **measure it** with calipers and write the numbers on #5:
- [ ] square width (mm), playing-area width (8 x square), border width (mm), board thickness (mm, the top surface above the table);
- [ ] king height and base diameter, and the same for one pawn, one knight and the queen;
- [ ] compare: the arm is designed for squares up to **57 mm with borders up to 51 mm** (`src/robot/arms/VERIFICATION.md`; pan axis at `layout.recommended_gap(border, square)`: 100 mm for borders up to 40 mm, 113 mm for 41-51 mm). Pieces: the slimmer-fingertip study (`hardware/so101_extended_print/FINGERTIPS.md` when merged) covers kings up to 95 mm. **Green means fits**: square <= 57 mm, border <= 51 mm, king <= 95 mm. If the squares are below about 45 mm, say so on #5: the long jaws are too wide for 35 mm squares (`PIECE_SETS.md`).

## 6. Camera calibration photos (#35, #20)

1. [ ] Mount the overhead camera as `src/pieces/camera/README.md` "How to mount" says (lens at the pose printed by `overhead_pose.py` for your board; pole independent of the 250 mm plate, NEVER on the arm plate; fixed focus, autofocus off; check every square is at least 40 px and the border at least 5% inside the frame; park the arm in its rest pose and check no square is hidden).
2. [ ] Mount the diagonal camera so it sees the whole board from a corner direction at 35-55 degrees elevation, clamped, cable taped, focus fixed.
3. [ ] **Intrinsics, per camera:** print the ChArUco sheet at 100% (measure one square with calipers: that is the scale), take 15-25 photos with the sheet tilted, covering the frame corners and edges, then `python src/robot/calib_charuco.py calibrate "photos/<cam>/*.jpg" --square_mm 30 --out calib/<cam>.json`; accept at RMS < 0.7 px.
4. [ ] **Extrinsics, both cameras at once** (`docs/board_geometry.md` section A.3): lay the sheet flat where the board will go, one photo with each camera (arm out of view), then jog the gripper tip by hand onto at least four ChArUco inner corners spread over the sheet and record the arm FK x, y, z; do not move the sheet in between. The jogging is done with the leader through `teleop_long.py` (stage 3) with nothing near the sheet but the tip.
5. [ ] Record the board thickness; place the real board; take one simultaneous snapshot of both cameras; run `board_geometry.py` (`docs/board_geometry.md` section B); check the overlay in both views and **touch-test** a1, h8 and e4 by hand (pass: within 2 mm at the corners, 1.5 mm at the centre).
6. [ ] Redo after any bump (`docs/board_geometry.md` section D). Send the photo folders' location and the printed square size to the camera agent on #20 / #35.

## 7. Real-arm bring-up (#4, #8, then #6). **Only with you at the robot, the E-stop in reach, the workspace clear.** Long arm = `teleop_long.py` ONLY, in three stages

Never use `lerobot-teleoperate`, `lerobot-record` or the stock path of `record_demos.py` with the long follower (`AGENTS.md`; the shell guard in `setup/env.sh` refuses them). Follower id `so101_long_follower`, leader id `leader`. Full detail: `docs/LEADER_STOCK.md` "Teleop and calibration steps".

0. [ ] Power: follower on the 12 V supply, leader on its own 5 V supply. Find the ports (`ls /dev/ttyACM*`).
1. [ ] **Calibrate** the leader (`lerobot-calibrate --teleop.type=so101_leader --teleop.port=<p> --teleop.id=leader`, middle pose, sweep every joint) and the long follower (`lerobot-calibrate --robot.type=so101_follower --robot.port=<p> --robot.id=so101_long_follower`): sweep shoulder_lift down only to the spring post, never force it; **never edit the calibration JSON**.
2. [ ] **Stage 1, `--dry-run` (follower never connected):**
   `python src/robot/arms/leader_stock/teleop_long.py --leader-port <leader port> --dry-run`
   Expect shoulder_lift offset about -21 deg and every other joint within about +-3 deg; push the leader's shoulder back past -58 deg and see the `[clip]` line. A bigger offset elsewhere means a missed stop: recalibrate that arm.
3. [ ] **Stage 2, `--check-only` (live connection, read-only, nothing is sent):** hand-pose both arms in the same READY pose, then
   `python src/robot/arms/leader_stock/teleop_long.py --leader-port <leader port> --follower-port <follower port> --check-only --i-am-at-the-robot`
   It prints follower minus command per joint and suggested `--trim` values; above about 2 deg on any joint, stop and recalibrate.
4. [ ] **Stage 3, live (`--i-am-at-the-robot`):**
   `python src/robot/arms/leader_stock/teleop_long.py --leader-port <leader port> --follower-port <follower port> --i-am-at-the-robot [--trim JOINT=DEG ...]`
   Start from READY, one joint at a time, then a move without pieces, then the tests T3, T7, T8, then play. Watch the follower's gripper, not your hand. Ctrl-C stops. Afterwards read the clip summary and the clip log.
5. [ ] **Hover check (#8):** with stage 3 running and no pieces on the board, hand-move the leader so the follower's fingertip hovers 2 cm above a1, h1, a8, h8 and e4 of the measured board model (`board_model.json` from section 6); compare the follower's reported joint angles and FK position with the model square centre; write the per-joint residuals to `calib/joint_residual_deg.json` only with the owner of #8. Residuals above 2 deg on one joint point at a calibration sweep that missed a stop.
6. [ ] **First pick and place (#6):** king e2-e4 slow, hand on the E-stop, then each piece type; record demonstrations with `record_long.py` (same three stages) when the IK player is not used.

When a step fails, stop and post the console output on the issue (#4 for bring-up, #8 for the hover check, #71 for structure, #61 for the base) instead of changing settings.
