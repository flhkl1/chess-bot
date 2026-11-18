# Long arm: verification checklist

The long arm is the stock SO-101 with the **upper arm +140 mm and the forearm +150 mm** (preset `long` in [`make_arm.py`](make_arm.py): plates 282.2 and 280.7 mm, joint spans 254 and 285 mm), a shoulder gravity spring, 12 V servos and a hold-down base. This page lists every check that has to hold for it to work, the evidence, and the gaps. Everything below is simulation or hand calculation; **nothing has been printed or measured on a real arm yet**. Gaps are marked **GAP**.

Design basis (set by the user's requirements): 57 mm squares, every square all-green (grasp a pawn AND a king at <= 15 deg tilt, plus carry over a king, tray and clock), board border up to the realistic maximum of 51 mm, base distance error +-10 mm, board yaw error +-1 deg.

| # | Check | Result | Status |
|---|---|---|---|
| 1 | Reach, all-green, 57 mm | all 64 squares at <= 15 deg (most vertical), border 51 mm, +-10 mm, +-1 deg | pass |
| 2 | Borders | holds to a 76 mm border without margin; minimal point, window 5 mm | pass |
| 3 | Collisions with pieces | cylinder check: 60/64 at <= 15 deg; the IK player's mesh planner: 32/32 start-position grasps at borders 51 and 25 mm (pan axis >= 85 mm) | pass (two models disagree on c7-f7) |
| 4 | Servo torque with the spring | follower shoulder 1.63 N.m peak (SF 1.8), leader 1.24 | pass, needs the spring |
| 5 | Printed links: strength, stiffness | SF >= 7.7 (stall), tip droop ~2 mm at 1 g | pass, stiffness flagged |
| 6 | Base stability | clamps >= 100 N each + bolts; plate must be asymmetric | pass with a design rule |
| 7 | Spring: clearance, hooks, rating | 7.6 mm clearance, <= 26 N working (31 N at the stops) | pass in sim, **GAP** (real spring, cables) |
| 8 | Printability of the final STLs | fits the X1C on the diagonal, NOT the Prusa MK3S+ | pass on X1C, **GAP** (Prusa, final STLs) |
| 9 | Cable lengths | +155 / +165 mm per hop needed | pass on paper, **GAP** (measure) |
| 10 | 12 V power | Waveshare adapter takes 9-12.6 V; all servos must be 12 V | **GAP** (supply and servos not bought) |
| 11 | IK sim with the long arm | final preset: c7c5, d7d5, e7e5, f7f5 at 1.6-2.0 mm, tilt 0, no knocks (border 51 mm) | pass in sim |
| 12 | Leader | gravity 2.05 N.m at full stretch, spring halves it | pass in sim, **GAP** (holding torque unmeasured) |

## 1. Reach (all-green) and the design margin
- Definition: grasp pawn (mid-height) and king (65% height) on all 64 squares at <= 15 deg tilt, carry a pawn over a king (<= 30 deg), tray and clock reachable. Code: [`src/robot/analysis/robust.py`](../analysis/robust.py), [`frontier.py`](../analysis/frontier.py), [`reach.py`](reach.py) (planar model, FK matches MuJoCo to 2 micrometres).
- Margin: the pan axis may be off its nominal distance by +-10 mm and the board yawed +-1 deg (`reach.YAW_DEG`); `robust.py` accepts a (dU, dF) only if all 9 combinations pass.
- Result: the minimal total extension is **290 mm** (`dU + dF`), e.g. 130/160, 135/155, **140/150**, 145/145; the splits 130/160, 135/155 and 140/150 tie for the widest nominal window (5 mm: pan axis 111-115 mm from the playing area at a 51 mm border; 145/145 has only 3 mm) and 140/150 is chosen because the two plates then have the same length (282 and 281 mm); `long150` (150/150, total 300) has 15 mm. Evidence: [`results/arm_long/robust_border51.json`](../../../results/arm_long/robust_border51.json), [`fig_margin_frontier.png`](../../../results/arm_long/fig_margin_frontier.png).
- Heat maps (the user's style) at the chosen point: border 51 mm nominal, the two worst margin corners, and border 25 mm, all 64/64 green: [`results/arm_long/fig_heat_final.png`](../../../results/arm_long/fig_heat_final.png).

## 2. Borders
Real boards have a border between the playing area and the board edge, and the arm base (pan housing about 40 mm radius) cannot stand on it.

| board | squares / overall | border | source |
|---|---|---|---|
| roll-up vinyl tournament board | 2.25 in squares, 20 in | ~25 mm (derived: (20 - 18) / 2 in) | [House of Staunton listing](https://www.houseofstaunton.com/the-house-of-staunton-vinyl-chessboard-2-25.html), [Chess House](https://www.chesshouse.com/products/20-vinyl-roll-up-chess-board) |
| USCF tournament boards | 2.25 in squares, 20-22 in | 25-51 mm (derived) | [uscfsales size guide](https://www.uscfsales.com/blogs/chess-boards/chess-board-size) |
| FIDE championship boards | 5-6 cm squares, 50-55 cm | 22-49 mm (derived) | [FIDE annex 6.14.2](https://doc.fide.com/docs/DOC/2FC2021/Annex_6.14.2.pdf), uscfsales |
| DGT Smart Board | 55 mm squares, 520 mm | ~40 mm (derived) | [DGT](https://www.digitalgametechnology.com/products/tournament-e-boards/dgt-tournament-e-board-wengé) |
| DGT wooden e-board | 55 mm squares, 540 mm | ~50 mm (derived) | DGT |
| our Amazon set B07LF51GRC | not retrievable | **GAP**: measure it (issue #5) | |

The listings state overall sizes, not borders: the borders are our arithmetic. Kripner's sim board has 23.5 mm.
- Layout rule ([`layout.py`](layout.py), `python layout.py --border 25`): pan axis >= max(100 mm, border + 40 mm housing + 10 mm margin) from the PLAYING area, placed at `recommended_gap` = 100 mm for borders <= 40 mm and 113 mm for 41-51 mm (the robust window with the +-10 mm / +-1 deg margin is 85-115 mm at a 25 mm border, 100-115 mm at 40 mm, 111-115 mm at 51 mm); tray and clock centres >= border + 35 mm beyond the playing area. [`reach.set_border(w)`](reach.py) applies it; `heat_options.py --chosen --border W` draws the border; `collide.py --border W` puts it in the MuJoCo scene.
- Frontier by border (all-green dU + dF needed, no margin): 250 mm at borders <= 25 mm, 275 mm at 40-50 mm. The old +125/+125 holds only to a 32 mm border; **+140/+150 holds to 76 mm**, +150/+150 to 86 mm ([`border_limit.json`](../../../results/arm_long/border_limit.json), [`fig_border_frontier.png`](../../../results/arm_long/fig_border_frontier.png), [`fig_border_limits.png`](../../../results/arm_long/fig_border_limits.png), [layout figure](../../../results/arm_long/fig_layout_border.png)).

## 3. Collisions with pieces (MuJoCo, cylinders at FIDE proportions, whole arm and base)
- Method: [`collide.py`](../analysis/collide.py); a pose counts as free if no arm or base geom touches another piece or the board slab, tilt <= 15 deg.
- Result at borders 25 and 51 mm: initial position 60/64 squares free; the four blocked squares are **c7, d7, e7, f7** (pawns in front of the tall rank-8 pieces: the open gripper touches the queen/king/bishop behind). With tilt up to 45 deg on the +150/+150 arm (same geometry within 10 mm) only e7 stays blocked (largest tilt used 35 deg). A fully occupied random board: 72-75% free (a stress test, not a legal position). [`collide_long_57_b51.json`](../../../results/arm_long/collide_long_57_b51.json), [`collide_long_57_b25.json`](../../../results/arm_long/collide_long_57_b25.json), the 45 deg run for the +150 arm [`collide_ext150_57_b25_t45.json`](../../../results/arm_long/collide_ext150_57_b25_t45.json).
- **Cross-check (IK-player agent, final +140/+150 arm, mesh planner with real piece meshes, oracle poses with 10% offsets):** all 32 pieces on ranks 1, 2, 7, 8 are grasp-planned and c7c5, d7d5, e7e5, f7f5 are executed at tilt 0 deg with 1.6-2.0 mm placement error and no knocks at a 51 mm border (pan axis 101 mm). The planner turns the jaw axis along the file (heading 220-270 deg) to straddle a pawn between its rank-7 neighbours; my cylinder check kept the roll fixed, which is why it blocked c7-f7 (so that part of the gap is closed by the jaw heading, not by tilt). At a 25 mm border with the pan axis at 75 mm the two KINGS (e1, e8) fail (e8 best clearance 0.8 mm at -15 deg, e1 no IK-feasible pose): the tall king next to the base cannot be grasped from 75 mm, while 85 mm and 100 mm give 32/32 with kings. **Layout rule therefore: pan axis >= max(100 mm, border + 50 mm)** (`layout.near_gap`; 85 mm already grasps the kings, 100 mm is needed for the spring, see item 7). Cables and the fingers' padding are not modelled.

## 4. Servo torque with the spring (12 V STS3215, stall 30 kg.cm = 2.94 N.m; 1/345 on every follower joint)
- Method: [`torques_spring.py`](../analysis/torques_spring.py): MuJoCo inverse dynamics (gravity, 60 g weighted king, accelerations, +10% friction margin) along six pick-and-place pairs at peak joint speeds 1 and 2 rad/s, worst layout (51 mm border, pan axis 113 mm, farthest squares), tendon spring included.
- Follower, 2 rad/s: shoulder_lift **2.87 N.m peak without the spring (SF 1.02: not acceptable)**, **1.63 peak / 1.03 RMS with it (SF 1.8, 35% of stall RMS)**; elbow_flex 1.43 peak (SF 2.1); wrist_flex 0.22. Leader (no payload): shoulder 2.48 -> 1.24. [`torques_spring.json`](../../../results/arm_long/torques_spring.json).
- 7.4 V servos (stall 1.91 N.m) cannot hold the shoulder: 12 V servos (30 kg.cm) on follower shoulder_lift and elbow_flex, and on the whole bus (see 10).
- Accuracy (encoder +-0.044 deg + 0.5 deg backlash per joint): worst-case tip error 14.7 mm at r = 540 mm, 16 mm at 600 mm (RMS 8-9 mm); backlash is largely repeatable, wrist-camera correction removes most ([`tradeoffs_ext150.json`](../../../results/arm_long/tradeoffs_ext150.json), +150/+150 numbers, +-0.5 mm of the chosen point).

## 5. Printed links: strength and stiffness (PLA, 4 walls, 20% gyroid, stiffness x0.7)
- Method: [`fea_links.py`](../analysis/fea_links.py), [`fea_candidate.py`](../analysis/fea_candidate.py) (scikit-fem voxel model; the tools are in `~/.local/opt/fea`). Loads: 3 g on the distal mass + peak joint torque, and a servo-stall case (2.94 N.m).
- Result for the stock-stretched plates at the chosen lengths ([`results/arm_long/fea_final/fea.json`](../../../results/arm_long/fea_final/fea.json)): upper arm +140 operating 2.1 MPa (SF 21 vs 45 MPa in-layer yield), stall 5.9 MPa (SF 7.7); forearm +150 operating 1.5 MPa (SF 30), stall 3.2 MPa (SF 14). The earlier thin-rail vs stock-section comparison (+125): strength fine, thin-rail upper arm 2.0-3.2 mm plate-tip displacement vs 1.4 mm in the stock section ([`results/arm_57mm/`](../../../results/arm_57mm/)).
- Stiffness: scaled with length cubed, the upper arm in the stock section droops about 1.6 mm at the plate tip at 3 g (about 2.0 mm at the TCP at 1 g); the thin-rail upper arm about 2.4 mm. **Cut the upper arm in the stock section.**
- **GAP:** the voxel model does not resolve screw bosses, servo pockets or layer adhesion; hand check: horn bolt circle 74 N per screw (~5 MPa bearing). PLA softens at 55-60 degC and a servo case reaches 60-70 degC near stall: PETG for small parts next to servos. No measurement of real sag.

## 6. Base stability
- Method: [`stability.py`](../analysis/stability.py): arm mass 0.69 kg, centre of mass 380 mm ahead of the pan axis at full reach; overturning moment 6.4 N.m under 2.5x dynamic load, 5.5 N.m with a servo stall ([`stability.json`](../../../results/arm_long/stability.json)).
- Design rule that follows: the plate cannot extend much in front of the pan axis (the pan axis is 113 mm from the playing area and the board border is 51 mm, so the plate must stay clear of the border). The print kit's plate: 250 mm deep, pan axis 45 mm from the front edge (55 mm from the playing area at a 100 mm gap, 15 mm clear of a 40 mm border; 68 mm at the 113 mm gap for a 51 mm border), 0.7 kg. The rear clamps must then supply (2 x 7.19 - 0.86) / 0.25 = **54 N total** (SF 2 on the dynamic case, M = 2.5 x 6.77 N x (0.380 + 0.045) m = 7.19 N.m) and (1.5 x 5.81 - 0.86) / 0.25 = 31 N for a servo stall: **two clamps of >= 100 N each**, and bolt the plate (4 x M4): the pan servo can put 2.94 N.m of yaw into the plate.

## 7. Spring
- Spec: extension spring, **0.302 N/mm**, 70 mm free length, <= 2 N initial tension; working length 54-155 mm, <= 25.8 N; 173 mm and 31.3 N at the lift hard stops (rate for >= 40 N and >= 180 mm extended, or two springs in series). Anchors (in the arm plane): base post on the PAN-ROTATING shoulder part, **110 mm behind and 40 mm above the lift axis** (MJCF `shoulder` body (0.0796, -0.0183, -0.0942) m); upper-arm eye **58 mm along the link and 25 mm off its back edge**, a lug standing off the plate (`upper_arm` body (-0.058, 0.025, 0) m). Code and numbers: [`spring_validate.py`](../analysis/spring_validate.py), [`results/arm_long/spring.json`](../../../results/arm_long/spring.json), [`fig_spring_torque.png`](../../../results/arm_long/fig_spring_torque.png).
- Validated in MuJoCo as a tendon: peak static shoulder torque over the board-reaching poses 2.23 -> 1.13 N.m (follower), 1.91 -> 0.80 (leader); the path stays >= 7.6 mm from every arm collision geom over q1 -60..+60 deg and six elbow/wrist shapes, >= 125 mm above the table (behind the base, far from the pieces); servo position tracking error is unchanged (0.144 deg) and the shoulder holding torque halves (1.92 -> 0.95 N.m), so the IK player is unaffected.
- Base hook clearance from the arm geometry vs shoulder_lift ([`spring_clearance.json`](../../../results/arm_long/spring_clearance.json)): 7.4 mm at -60 deg, 13.4 mm at -57 deg, 17 mm at -55, 27 mm at -50, >= 46 mm for lift >= -40 deg. The board needs lift >= -57.3 deg (nearest squares); READY is -39 deg. So: base pin <= 6 mm radius (the spring's end hook wraps it) and a **software soft limit lift >= -58 deg (hard stop -60 deg)** in the follower and the leader mapping (model-radian zero = range midpoint, the `so101_kin` convention; the 57 mm board with a 25 mm border needs down to -57.5 deg).
- Structural study (#53, branch `structural`: `results/structural/spring_signfix.json`, `spring_d_sweep.json`): with the pan axis only 70 mm from the playing area, 4 near-base poses (rank 1, squares x = 3, 4) need lift down to -66.5 deg (beyond the -58 deg soft limit) and 6 rank-1 poses (r = 103-130 mm) have a sign-flipping shoulder torque (gravity crosses zero near lift -45 deg while the spring is slack); at **100 mm** all 128 grasp + carry poses are reachable at <= 15 deg, the lowest lift is -49.5 deg, the shoulder torque keeps one sign (-1.05..-0.05 N.m) and the far-corner torque is unchanged; 90 mm still flips 2 poses. Hence MIN_GAP = 100 mm. All-green with the +-10 mm / +-1 deg margin holds at 100 mm for borders <= 40 mm (my reach model), and the MuJoCo cylinder check at a 25 mm border and 100 mm gives the same result as before (c7-f7 blocked only with a fixed jaw roll).
- Real spring (print kit, Amazon 22-piece assortment, 1.2 mm wire, 12 mm OD; rate and free length are only estimated: 0.38 N/mm at 70 mm ... 0.24 at 100 mm): a longer free length is slack where the arm is near vertical and cancels less (rate/free length -> peak shoulder torque from 2.23 N.m: 0.30/70 -> 1.13, 0.38/70 -> 0.84, 0.31/80 -> 1.23, 0.27/90 -> 1.48, 0.24/100 -> 1.66). Rule: measured rate >= 0.30 N/mm, free length <= 75 mm, or take up the excess free length with a non-stretch cord at the eye (cord = free length - 70 mm); working force <= 25 N.
- **GAP:** the real spring (rate, free length, rated load) is unmeasured, and the printed post and lug come from the print-kit agent (`hardware/so101_extended_print/`, branch print-kit-springs): check them against this spec. Cable routing near the spring is not modelled.

## 8. Printability of the final STLs
- Bed fit ([`bed_fit.py`](../analysis/bed_fit.py), rectangle rotated on the bed, no brim): plates are 282.2 x 67.3 mm (upper arm) and 280.7 x 64.5 mm (forearm). **Bambu X1C 256 x 256: both fit on the diagonal with 12.5 mm and 16.8 mm to spare (the limit is ~295 mm)**. **Prusa MK3S+ 250 x 210: do NOT fit (the limit is ~262 mm)**: on that printer each plate would have to be split, with a joint designed and checked by FEA; that is not designed. Use the X1C.
- **GAP:** the final +140/+150 STLs are produced by the print-kit agent (`tools/lengthen_link.py`); watertightness and the diagonal fit must be re-checked on those files (the +125 pair passed: watertight, winding consistent). Nothing has been test-printed; print ONE link first and check fit and sag.

## 9. Cable lengths
Each servo cable runs along a link, so the hops grow by 140 mm (lift to elbow) and 150 mm (elbow to wrist), plus 10% slack: +155 / +165 mm per hop; the kit specifies +250 mm cables on the elbow and wrist-flex hops, which covers it. **GAP:** the stock cable lengths were not measured; dry-fit before cutting anything. The leader needs the same.

## 10. 12 V power
STS3215 12 V version (30 kg.cm); the [Waveshare Bus Servo Adapter (A)](https://www.waveshare.com/bus-servo-adapter-a.htm) takes 9-12.6 V DC for ST-series servos, so a 12 V supply is fine, but **every servo on the bus must be 12 V** (7.4 V servos on 12 V burn out) and the leader has its own bus and supply. A supply of >= 5 A is advisable (two shoulder/elbow servos can draw 2.7 A each at stall). **GAP:** the servos and supply are not bought; part numbers (C018/C047) were not verified with a seller.

## 11. IK sim with the long arm
[`media/e7e5_long57.mp4`](media/e7e5_long57.mp4) and the [GIF](media/e7e5_long57.gif): e7-e5 on a 57 mm board in the IK sim with the long arm: 1.7 mm placement error, no knocks, max tilt 0 deg, the clock pressed, home pose at the end (numbers from the run that produced the video). The video was made with the earlier `long` preset (+125/+125) and without a modelled border. The IK-player agent re-verified the FINAL arm (+140/+150, `ext:140,150`): 32/32 grasp plans and four executed pawn moves at 1.6-2.0 mm, tilt 0 (see item 3), shoulder_lift soft limit -57 deg in its sim. **GAP:** its log and a refreshed video are not yet published, and the spring and post are not in that sim (position control, so unaffected; the post limits the lift range).

## 12. Leader
Same plates (the leader uses the identical upper-arm and forearm STLs, kit `LEADER.md`), the same spring, 1/345 servos on shoulder and elbow. Unpowered gravity torque at full stretch: shoulder 2.05, elbow 0.90 N.m (stock leader 0.85 / 0.45); the spring brings the shoulder to ~1.0 over the working poses. **GAP:** the holding torque of an unpowered STS3215 by gear friction is not published: measure it; if the leader still sags, hold the shoulder with a small torque limit.

## Open items (all of them)
1. Collision-free grasps: the cylinder model blocks c7-f7 but the mesh planner does not; kings need the pan axis >= 85 mm (item 3).
2. Real-arm sag, backlash, servo temperature and spring preload (items 4, 5, 7).
3. Final +140/+150 STLs from the print kit: watertight and bed-fit check; Prusa needs a split joint if it must be used (item 8).
4. Amazon spring and printed anchors from the print kit (item 7); measure the stock cable lengths (item 9).
5. 12 V servos, supply and bus (item 10).
6. Publish the IK player's final-preset log and a refreshed video (item 11).
7. Measure our board's border (issue #5).
- Structural verification of the final long arm (#53): PASS / FAIL / PENDING table with safety factors for the links, horns, screws, ear, bracket, splice, base designs and the TCP budget in [`docs/STRUCTURAL_VERIFICATION.md`](../../../docs/STRUCTURAL_VERIFICATION.md) (code `src/robot/analysis/structural/`, deck `results/structural/feh/`).
