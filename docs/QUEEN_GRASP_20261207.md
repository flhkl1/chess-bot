# 2026-12-07 evening: why the long arm's queen moves fail (#542)

Two queen failures on the long arm, 42 mm board, both on `jack/overnight-1207`:
1. 14:09, `ik.sh move` e5→g7: the queen tilted and swung in the jaws and landed ~28 mm off.
2. 17:55, `play_game.py` d1→a4: "grasp: jaw closed on nothing".

Branch `jack/queen-grasp` (this PR). Data: `results/queen_grasp_1207/`. Scripts: `scripts/long_arm/queen_grasp/`. The rig's logs were only read; nothing drove the arm or opened a camera.

## Summary

| | cause | fix in this PR | still needs the arm |
|---|---|---|---|
| queen swings | **The planner's queen is the wrong piece.** The board carries its own wooden set. The d1 piece is 81 mm tall; the planner models the nov21 plastic queen, 50 mm. The 27.5 mm grip lands on the real piece's lower cone, 5 mm *under* its centre of mass. Two pads on a turned piece touch it on rings, so the grip is a hinge about the jaw line, and a hinge at or under the centre of mass does not hold the piece upright. | Measured profiles for the wooden queen and king (`calib/piece_profiles_long.json`). New rule `setup.grasp_min_above_com_mm` 5: every grip but the knight's sits ≥ 5 mm above the piece's centre of mass. Queen: 27.5 → **52.5 mm** (the neck under the crown, 20 mm above the centre of mass). King: 37.5 → **55.0 mm**. | a queen and a king move (list below) |
| d1 miss | **The pan stood 1.8° short from the hover onward**: a 1.5° pan move never broke its stiction. That is 18 mm at 570 mm reach, and at the searched heading (210°) it lies along the jaw axis, so the moving jaw came down onto the piece. The pre-close settle ran (~1 s) but could not trim: the load guard froze every joint (the roll's own push 16.8 %, then the wrist flex on the piece). | `setup.trim_pan_roll`: the pan and the roll trim through the grasp descent while their own commands are still, outside the lift/elbow/flex load guard, once per grasp. | a rank-1 grasp with the pan |
| the plan's own 13 mm at d1 | Not an error. The TCP sits on the fixed pad, `piece + (rg_plan + 2.8 mm) · j` (`Motion.tcp_from_center`). rg_plan is the widest radius above the grip + 2 mm (10.3 mm on the model queen). The heading came from the clearance search (yaw 210°, tilt 8°; the default had 2.6 mm to a neighbour). | — | — |

**Also found:**
- **Bishop, knight and rook are wrong too.** The wooden bishop, knight and rook stand ~62 / ~50 / ~48 mm. The planner has 36 / 40 / 33 mm. Every clearance that uses "the tallest piece" (the go-home floor, transport heights) was set for a 53 mm king against a real 81 mm piece. This PR fixes the queen and king, which makes the tallest piece 81 mm. Bishop, knight and rook still need measuring.
- **King and queen look swapped on the board.** The d-file piece (pointed top, 81 mm) is taller than the e-file piece (ball top, 73 mm), on both sides. A Staunton king is always the tallest piece. For the robot only the shape on each square matters, and the profiles follow Jack's setup: "queen" = the d-file piece. Jack may want to check.

## 1. The queen swings in the jaws

### What the real queen is
- `calib/piece_profiles.json` (and the rig's copy, which only rescales the pawn to main's 34.4 mm wooden pawn) is the **nov21 plastic set**: king 53, queen 50, bishop 36, knight 40, rook 33 mm.
- The overhead frames show the 42 mm board's own **wooden** set (`runs/read_start_171004`, `game_1963_22_planner_174848/verify_001`).
- **Measured** from the rig's calibrated overhead camera (today's pose, `extrinsics_long.json`):
  - `rectify_piece.py` resamples the frame onto the vertical plane through a square's centre, at 10 px/mm, so a piece reads as width against height.
  - One view only, so heights are ±3 mm: a piece off-centre along the line of sight reads taller or shorter. Widths are ±1 mm.
  - Check: the d2 pawn reads 35 mm; main measured 34.4.

The rectified side views (from the rig's overhead camera) are kept on the rig PC (`chess-bot-long-arm/runs/queen_king_side_views_1207.jpg`), not committed: the repo is public and camera images need Jack's OK.

| piece (square, Jack's setup) | height | profile (diameter, mm) | centre of mass (uniform wood) |
|---|---|---|---|
| "queen" (d1, pointed top) | 81 | base 24 → cone → 13 at 30–35 · collar 19 at 41 · neck 12 at 52 · crown 18.5 at 62 · bud to 81 | 32.6 mm |
| "king" (e1, ball top) | 73 | base 24 → cone → waist 12.5 at 30 · collar 19 at 38–41 · body 15.5–17.5 at 45–65 · ball | 29.4 mm |
| bishop / knight / rook / pawn | ~62 / ~50 / ~48 / 35 | not measured | — |

**Cross-check from the jaw.** The stall angle at each 14:0x close gives the real width at the real grip. Compare it with the twin's own stall on its model piece:

| piece | grip | real − model width |
|---|---|---|
| king | 37.5 | +3.0 mm |
| bishop | 22.5 | +2.1 |
| queen | 27.5 | −0.1 |
| rook | 20.0 | +1.7 |
| knight | 17.5 | +3.7 |

Only the queen matched the model's width. That is because the real 81 mm piece happens to be ~15 mm wide at 27.5 mm on its cone, the same as the plastic queen's band.

### Why it swings
- **The landing in the jaw frame** (`carry_axes.py`, run `20261207_140928`):
  - At the release the jaw axis (piece → fixed pad) pointed at −110° in the robot frame.
  - Jack's landing (+20, −20) mm splits into **+25.6 mm along the pads** and +12.0 mm along the jaw axis.
  - The piece rotated about the jaw line.
  - The other five pieces' landings are within 5 mm.
- **The arm did its job.**
  - Joint tracking at the close and at the release was within 0.9° on every joint.
  - The carry was gentle: peak TCP acceleration 0.3 m/s² along either axis, 0.17 m/s.
- **Geometry of a pad grip on a turned piece:**
  - A pad on a cone or a convex ring touches it at one point per side. The two points define the jaw line, and the piece can turn about it, held only by the pads' spin friction.
  - With the centre of mass under the jaw line, gravity hangs the piece straight (a pendulum).
  - At or above the jaw line it is neutral or tips over, and any disturbance (the jaw's close, the lift-off, the gripper's own pitch and roll during the carry) turns it.
- **The old choices:**

| piece | grip | centre of mass | grip − centre of mass |
|---|---|---|---|
| real queen | 27.5 | 32.6 | **−5.1 mm** (on the cone) |
| real king | 37.5 | 29.4 | **+8.1 mm** (on the collar) |
| nov21 plastic queen (the planner's model) | 27.5 | 20.6 | +6.9 mm |

The king hung, and the queen swung. The planner thought the queen was fine because its model queen hangs.

### The fix
1. **`calib/piece_profiles_long.json`**, which the rig config now names:
   - the queen and king above (their diameter tables are in the file);
   - the rig's pawn;
   - bishop, knight and rook still nov21, flagged in the file.
2. **The centre-of-mass rule** (`ik_chess.grasp_height`, `setup.grasp_min_above_com_mm`, off unless set; the rig sets 5 mm):
   - Candidate grip centres must lie at least that far above the centre of mass of the profile's solid of revolution.
   - That centre of mass assumes uniform density; a weighted base only lowers it, so the rule errs on the safe side.
   - 5 mm is the arm's height error after the droop surface (ruler holds: 4.5–5.3 mm rms).
   - Knights are exempt: they are gripped on the base collar by design.
3. **Why the rule is needed even with the right profile.**
   - Sampled at measure_pieces' own heights (z = 5k + 2), the measured queen still gets 27.5 mm from the flat-band chooser alone, 5 mm under its centre of mass: the cone reads as a "flat band".
   - Sampled at the chooser's convention (z = 5k, what the file has), the chooser takes the neck at 52.5 mm.
   - The rule makes the result independent of that sampling.
   - `test_grasp_height.py` pins both.
4. **What the rule does elsewhere:**
   - On the nov21 set it moves only the rook, by 1 mm (20 → 21).
   - Queen 52.5 mm: the neck between the collar (19 mm) and the crown (18.5 mm). The pads span the narrow waist, so the piece cannot slide out vertically and hangs 20 mm under the jaw line.
   - King 55.0 mm: the cylindrical coronet body, +25.6 mm.
5. **Squeeze: unchanged (2°).**
   - On a ring, more squeeze raises the spin friction proportionally but does not change the hinge.
   - With the grip above the centre of mass, gravity, not friction, keeps the piece upright.
   - The pads' friction angle (jaw_mu 0.8: 39°) is far above the neck's and coronet's slopes (≤ 20°), so the squeeze cannot push the piece out.

### Twin check (rig config, nothing moves)
`queen_twin_check.py`, from the ready pose, with the rig's live config. Base = the live profiles; new = this PR. Moves: a lone black queen (white king out of the way), 18 moves over all ranks, plus 4 game positions (the 17:55 d1a4 among them). Results: `results/queen_grasp_1207/twin/queen_{base,new}.json`.

| move | live profiles (queen gripped at 27.5) | this PR (queen gripped at 52.6*) |
|---|---|---|
| d1d3 | ✓ 4.7 mm, grip tilt 8.0°, 29.3 s | ✓ 3.2 mm, grip tilt 8.1°, 30.2 s |
| d1a4 | ✓ 4.8 mm, grip tilt 8.0°, 28.5 s | ✓ 5.3 mm, grip tilt 6.6°, 36.4 s |
| d1h5 | ✓ 4.7 mm, grip tilt 8.0°, 28.3 s | ✓ 4.8 mm, grip tilt 7.5°, 36.7 s |
| e5g7 | ✓ 1.5 mm, grip tilt 0.0°, 26.7 s | ✓ 5.0 mm, grip tilt 0.0°, 23.3 s |
| e5e4 | ✓ 1.1 mm, grip tilt 0.0°, 24.8 s | ✓ 4.2 mm, grip tilt 0.0°, 24.4 s |
| d8d5 | ✓ 1.1 mm, grip tilt 3.1°, 24.8 s | ✓ 2.8 mm, grip tilt 5.1°, 26.5 s |
| d8a5 | ✓ 0.8 mm, grip tilt 2.9°, 26.6 s | ✓ 3.0 mm, grip tilt 5.0°, 28.0 s |
| a1a3 | ✓ 3.8 mm, grip tilt 15.0°, 30.9 s | ✗ invariant: (b) b_Q_0 tilted 3.1 deg |
| h1h3 | ✓ 3.1 mm, grip tilt 15.0°, 33.5 s | ✓ 11.7 mm, grip tilt 15.9°, 38.1 s |
| a8a6 | ✓ 1.9 mm, grip tilt 0.0°, 34.4 s | ✓ 5.6 mm, grip tilt 0.0°, 28.8 s |
| h8h6 | ✓ 2.2 mm, grip tilt 0.0°, 30.0 s | ✓ 5.5 mm, grip tilt 0.0°, 29.5 s |
| b2b4 | ✓ 2.1 mm, grip tilt 0.0°, 26.5 s | ✓ 5.1 mm, grip tilt 0.0°, 26.6 s |
| g2g4 | ✓ 1.9 mm, grip tilt 0.0°, 30.4 s | ✓ 5.0 mm, grip tilt 0.0°, 29.5 s |
| c7c5 | ✓ 1.5 mm, grip tilt 0.0°, 24.4 s | ✓ 4.4 mm, grip tilt 0.0°, 25.8 s |
| f7f5 | ✓ 0.7 mm, grip tilt 0.0°, 24.1 s | ✓ 3.8 mm, grip tilt 0.0°, 25.8 s |
| d4d6 | ✓ 1.0 mm, grip tilt 0.0°, 29.2 s | ✓ 4.7 mm, grip tilt 0.0°, 22.8 s |
| e4b7 | ✓ 2.1 mm, grip tilt 0.0°, 30.2 s | ✓ 3.5 mm, grip tilt 0.0°, 22.1 s |
| a5h5 | ✓ 2.6 mm, grip tilt 0.0°, 28.9 s | ✓ 5.0 mm, grip tilt 0.0°, 25.4 s |
| game d1a4 | ✓ 2.8 mm, grip tilt 8.0°, 30.4 s | ✓ 4.9 mm, grip tilt 7.0°, 43.9 s |
| game d1h5 | ✓ 1.3 mm, grip tilt 8.0°, 30.5 s | ✓ 4.8 mm, grip tilt 7.0°, 37.4 s |
| game d8h4 | ✓ 1.3 mm, grip tilt 0.5°, 28.5 s | ✓ 1.7 mm, grip tilt 4.3°, 28.9 s |
| game d1e2 | ✓ 2.9 mm, grip tilt 8.0°, 26.8 s | ✓ 2.5 mm, grip tilt 7.8°, 33.1 s |

\* The twin ran before a 0.1 mm fix to the chooser's grid: queen 52.6 / king 54.9 there, 52.5 / 55.0 now.

| | live profiles | this PR |
|---|---|---|
| plans | 22 / 22 | 21 / 22 |
| twin put-down error, median / max | 2.0 / 4.8 mm | 4.8 / 11.7 mm |
| time on the arm, median | 28.7 s | 28.8 s |
| planning per move, median | 11.7 s | 37.2 s |

- **The tall queen costs the twin 2–3 mm of put-down accuracy everywhere.**
  - It is gripped high: a hinge above the centre of mass, with 28 mm of crown above the pads.
  - It is not gripped fixed-pad-first, so the moving jaw pushes it ~7 mm across the board before the close.
- **Rank-1 corners are the weak spot.**
  - They need a 15° tilted grasp, and the hanging piece does not follow the gripper's tilt the way the planner's rigid in-hand model assumes.
  - a1a3: the queen ends the ply tilted 3.1° against the twin's 3° invariant.
  - h1h3: the put-down is 11.7 mm off.
  - A queen rarely starts on a1/h1. Rank 1 from d1 plans and places within 3–5 mm.
- **The live column says nothing about the real arm.** Its 1–2 mm come from the twin's 50 mm plastic queen, which is not the piece on the board.

## 2. The d1 miss

From `runs/game_1963_22_planner_174848/rec/20261207_174851/joints.jsonl` (`close_fk.py`; FK on the rig's current calibration):

| at the close | TCP − d1 centre (x, y, z over the surface-raised top) |
|---|---|
| plan | (−11.4, −6.7, 27.5) mm: the fixed-pad stand-off at heading 210°, 13.1 mm |
| measured | (−29.7, −15.4, 32.1) mm |
| difference | 20 mm: −10.2 radial (toward the base), +17.5 tangential |

**Per joint:**

| joint | measured − planned | effect on the TCP |
|---|---|---|
| **pan** | **−1.83°** | **18.2 mm tangential** |
| wrist flex | +2.28° | 6.1 mm radial |
| elbow | +1.72° | 4.5 mm radial, 9 mm down |
| lift | −1.52° | 14 mm up (the sag feed-forward; the encoders follow it) |
| roll | +3.3° | 0.4 mm |

**Along the jaw axis.** At heading 210° the tangential direction is nearly the jaw axis, so the gripper stood 20 mm too far toward the fixed-pad side. The moving pad was then ~3.6 mm from the piece's axis, i.e. over the piece.

**Timeline:**
- **168 s (approach).** The pan was already −1.74° off. Its whole move in the approach was 3.0 → 4.5°, and it never moved. The roll was 4.9° off at 23.6 % load, with no contact.
- **169.5–170.3 s.** The wrist flex fell 3° behind and its load rose to 25.6 % as the gripper came down: consistent with the moving jaw meeting the piece.
- **171.6–172.65 s.** The pre-close settle held the schedule at tick 304 and gave up after ~60 ticks with no improvement.
  - The trim never moved (sent − plan constant).
  - The load guard compares |load| − |gravity-predicted load| against 15 %: roll +16.8, flex +24.1, both over, so every joint froze.
- **175.3–177.7 s.** The jaw closed. At 176.81 the lift, elbow and flex jumped (the jaw slid off the piece), and the jaw closed to −8.7° on nothing.

**Why only the pan fix.**
- Contact (the jaw on the piece or the board) loads the lift, elbow and flex. It cannot be pushed through, and the guard rightly freezes those joints.
- Pan and roll carry no gravity torque, and a vertical contact does not load them, so their load is their own push on their own error.
- In a vertical grasp column both commands are constant. That makes the whole descent a hold for them.
- **`trim_pan_roll`:**
  - At the grasp (phases descent/close, kind approach, jaw still), each of pan and roll is trimmed (the same integral, gain and 4° cap) while its own command is still (< 2e-4 rad/tick) and the joint itself is standing.
  - The lift/elbow/flex load guard neither freezes nor bleeds it.
  - It stops for that grasp once the joint is within 0.15° or has moved past the plan, and keeps its correction. An integral that breaks a joint out of stiction overshoots, and pushing it back would hunt.
- On d1 that would have started at 170.5 s, with the jaw still ~10 mm above the piece.

## For the rig session: what to test on the arm

The new keys in `calib/ik_real_long.json`:
- `setup.piece_profiles`: `calib/piece_profiles_long.json`;
- `setup.grasp_min_above_com_mm`: 5;
- `setup.trim_pan_roll`: true.

The fast mover's grip table is keyed on `setup`, so rebuild it (`fast_warm.py`) after applying, or use the planner path (`ik.sh move` / `play_game.py`).

1. **Queen e5→g7** (`ik.sh move --fen "8/8/8/4q3/8/8/8/8 b - - 0 1" --move e5g7 --no-cameras --execute`, the 81 mm d-file piece on e5):
   - the session should print `queen 52.5`;
   - watch whether the pads close on the neck under the crown, and whether the piece hangs straight through the carry;
   - landing within 5 mm.
2. **King e5→e6** the same way (the e-file piece): `king 55.0`, on the coronet body.
3. **Queen d1→d3** (rank 1, tilt ~8°, alone on the board), then the game's **d1→a4** in its position:
   - with `trim_pan_roll`, the log should show the pan's sent − plan rising during the descent, and meas − plan under ~0.8° at the close;
   - the close should hold.
4. **Watch the crown under the gripper.** Gripped at 52.5 mm, 28 mm of crown and bud stand inside the gripper. The twin checks this against the measured profile, but the gripper's real palm and camera housing only approximate it.
5. **Anything that knocks a tall piece in transit.** The transport heights rise by ~28 mm (tallest 53 → 81 mm), which is the real height, so knocks should drop. Planning is slower (twin: ~27–57 s per queen move against 7–35 s).

What software cannot do here:
- **A two-view measurement of the whole set.** The diagonal camera points at the table edge; re-aim it, then run `measure_pieces.py`. Bishop, knight and rook are still the plastic profiles, and their grasp heights and neighbour clearances are wrong by 12–26 mm of height.
- **The pieces' real mass and centre of mass.** Weighted bases would only lower it; a kitchen scale and a balance point on the queen would confirm it.
- **The pan's P gain** (`servo_gains` has no pan entry, so it stays at 16 against 32 on the lift, elbow and flex). A pan move under ~2° does not happen at full reach. The trim works around that; a higher pan P would remove it, but that needs a supervised test for oscillation.
