# Offset-aware planning: pre-registered evaluation (cb-rix3)

Written BEFORE any evaluation job runs. Section 4's frozen numbers are filled in by a commit that precedes the first evaluation job; anything
decided after seeing results goes in a "Deviations" section at the end, never into the sections above it.

## 1. Question

Pieces on a real board are never exactly on their square centres (a person sets them, a release leaves 1-4 mm, a bump or a cable moves one). Does the
IK planner do better when it PLANS with where every piece actually stands, than when it assumes square centres, or than when it first straightens the
board and then assumes centres? "Better" is judged on both arms (stock SO-101 on the team board, long +140/+150 arm on the 57 mm board), by the
simulation, on the metrics in section 5. The user's stated preference is (ii); (iii) is the less preferred option and is measured to find out how much worse.

## 2. FIDE Art. 4.2.1 constrains all three planners

Only the player having the move may adjust a piece, and only after announcing "j'adoube" (`docs/FIDE_COMPLIANCE.md`; the arbiter flags
`ADJUST_NOT_OWN_TURN`, `ADJUST_NO_ANNOUNCE`, `ADJUST_AFTER_PRESS`). During the opponent's move the robot may LOOK (scan, measure) and PLAN, never touch.
So in every arm below, physical adjusting happens at the start of, or inside, the robot's own ply, announced, before the clock press. The scan taken
during the opponent's move is a prior only: the opponent's hand and move invalidate it, so it is re-confirmed at the start of the robot's turn.

## 3. The three planners (same perception stack, same seeds)

All three get positions through the SAME noisy perception (the board scan, `BoardScan`, and the wrist look at the hover), never through the
simulator's true state. An oracle arm (planner sees truth) is reported ONLY as an upper bound, not as a competitor.

| | what the planner believes about the pieces | physical adjusting |
|---|---|---|
| (i) centres | every piece on its square centre, upright, for target and neighbour clearance (today's real runner: the refiner bug made it exactly this). The wrist look at the hover still re-aims the grasp, as `mode="wrist"` does today | the existing scheduled check (`ScanPolicy`), as in main |
| (ii) offset-aware | per piece: scan estimate (x, y, yaw) + its own sigma. Neighbour clearance uses the estimate with a margin of k_sigma x sigma (k = 2); the grasp point is set by the wrist look at the hover (the scan is its prior, not the grasp point: scan error median 2.0 / p95 4.5 mm, a knight can read 9-14 mm off); the place target is the exact square centre; after the release the camera verifies the placement and, if it is off by more than the trigger, an announced j'adoube inside the same ply fixes it. A piece that blocks a safe plan or exceeds the trigger is adjusted on the robot's own turn only | in-ply, announced |
| (iii) j'adoube first | at the start of every robot turn: scan, adjust every piece at or over the trigger (up to the existing cap), then plan as in (i) | at turn start, announced |

Trigger = 10 % of the square side (5.7 mm at 57 mm, 2.7 mm at 27.25 mm); sigma-gate k_sigma = 2; the existing `ScanPolicy` numbers are kept, not retuned.

## 3b. Amendments made BEFORE any evaluation job (2026-11-24, after reading the code)

- The simulated planner was an ORACLE for neighbour clearance (`motion.Clearance` and `Motion.obstacles()` read the physics' true poses). The seam `world.perceived = {piece: (x, y, sigma)}` (cb-rix3) makes the planner's belief explicit; None keeps the old oracle (the upper-bound arm).
- Perception in the main table is `NoiseScan`: the true position plus the scan's measured error (per-axis sigma 1.8 mm: Rayleigh median 2.1, p95 4.4 mm, matching the measured 2.0 / 4.5; knights 4.0 mm). BoardScan (renders, EGL VRAM) validates this noise model on a subset and is NOT in the 20-seed loop. Knight yaw is not perceived (the planner keeps its facing prior, as before).
- (ii) re-centres at the START of its own turn only a piece over SEVERE_FRAC = 0.18 of a square (the existing `Player.adjust_frac`); everything over the 10 % trigger is fixed right after it places a piece (camera verify, announced, before the press). (iii) re-centres everything over the 10 % trigger at every turn start. "A piece that blocks a safe plan is adjusted first" is NOT implemented in this round (no retry-with-adjust path yet); it is reported as a limitation, not as a feature.
- The empirical start offsets (population a) are the INPUT. Population (b) (what the real robot's releases left on Nov 21) is compared with the simulator's placement error as a sim-vs-real gap, not fed in. Draws are bootstrap with a uniformly random direction.

## 3c. Amendments after the smoke jobs (2026-11-24 night), still before the main batch

Smoke (stock arm, team board, rank-8 one-move cases, seed 1, pose+grasp noise, 4 moves): oracle 4/4 move (2 with ok_violation); `centres` 0/4 (O-O and O-O-O refused: the believed clearance of the PARKED arm to a piece is -3.9 / -5.2 mm because the pieces really stand up to 2.7 mm off their centres; Qd6 and Kf8: no clear transport path); `jadoube` 0/4 (identical to centres at the first ply: no check is due at ply 0); `offset` with k = 2: 0/4 (the 2 x 1.8 mm = 3.6 mm margin was applied to the executor's contact guard too and refused the start pose; then no corridor on the tight board). Changes made because of it, not to flatter a planner: (1) the executor's contact guard uses the best estimate only (`min_dist(inflate=False)`); k x sigma stays a PLANNING margin; (2) k is a registered factor, k in {0, 1, 2}, reported separately (the user's offset-aware option is not judged only at k = 2); (3) these four rank-8 cases are part of the main table for the stock arm with N seeds, so refusals of `centres` are counted as failures, not removed.

## 3d. Deviation: N = 10 seeds per (arm, game, planner), not 20 (decided 2026-11-24, before the main batch runs)

Reason: the shared dibs queue. Each scorecard job (one planner, one seed, 4 rank-8 moves) takes 6-16 min of one core and 2.5 GB, and queue waits of 2-3 hours per job were measured the same night; 20 seeds x 3 planners x k factor x 2 arms does not finish in a useful time. N = 10 halves the evidence: the 95 % upper bound for a zero count of knocks is about 3/N moves, so it doubles. This is reported as a deviation next to every table, and no planner is declared the default on N = 10 alone: the decision rule of section 6 is applied to the intervals as they are.

## 3e. Deviation 2026-11-25 (supersedes 3d): a reduced cell list of 30 scorecard jobs, N = 3 seeds, one scenario, proposed before any main-batch job

Why: the N = 1 smoke (stock arm, rank-8 cases) showed the study arms mostly refusing before any motion, and two of the causes were harness faults that are now fixed (the j'adoube-first arm never acted at ply 0: `ScanPolicy.check_first_turn`; the executor's contact guard carried the planning margin). The remaining 0/4 results are geometric: k x 1.8 mm margins on both sides of a neighbour leave no corridor on the 27 mm board, where the oracle's own clearance is often 0.5-2 mm. A 90-job batch at the measured 2-5 h queue per job is not useful. Cells (30 jobs): arms {stock team27, long b57} x planners {oracle (upper bound), centres, jadoube, offset k=0, offset k=1} x seeds {1, 2, 3}, scenario = the four rank-8 one-move cases (O-O, O-O-O, Qd6, Kf8), pose + grasp noise, empirical start offsets (`--start-offsets calib/nov21_start_offsets_mm.json`). Dropped: offset k=2 (0/4 in the smoke; reported as such), full games (tour_k etc.), N = 10. Consequence: 12 moves per cell, so the 95 % upper bound for a zero count of knocks is about 3/12 = 0.25 per move: this study can show that a planner REFUSES or MOVES, not that it is safe. Wall-clock estimate with today's queue: about 30 x 15 min of one core at 3.1 GB each, two at a time when RAM allows, so 8-12 h including waits. The decision rule of section 6 is NOT applied to this evidence; it is reported as a pilot.

## 4. Conditions (frozen before the first evaluation job)

- Arms: stock (team board 27.25 mm squares, riser 43.1 mm, near edge 67.5 mm) and long (b57, riser 60 mm). Both through `scorecard.py`'s cell definitions.
- Games: `tour_k`, `tour_q`, `castle_k` (castling), `promo`; plus the one-move `rank8` cases for the stock arm.
- Start offsets: every piece displaced by a draw from the EMPIRICAL Nov 21 distribution, split in two populations that are never pooled:
  (a) human-set pieces (the 18:30 start position, n = 32 pieces, measured from the overhead frame), (b) robot-released pieces (every completed
  Nov 21 relocate whose after-frame is clean). Draws are bootstrapped with replacement, with a random yaw per piece from the same source; the sample sizes
  are stated next to every number. Offsets are in mm, not in square fractions, because Nov 21's pieces are absolute sizes (no piece scaling); the long arm's
  57 mm board therefore sees the same mm offsets as the 27.25 mm board (the trigger scales with the square, the offsets do not).
- FROZEN input (measured 2026-11-24 from the 18:45 game's start-position frames, overhead only, `YoloColourReader`, median of 9 frames per piece): 32 pieces, common shift (-0.8, +2.2) mm removed (the board's own placement), residual per piece median 3.2 mm, p95 5.2 mm, max 6.6 mm; frame-to-frame repeat spread median 0.4 mm. File: `calib/nov21_start_offsets_mm.json` (n = 32, so the tail beyond 6.6 mm is NOT represented; reported as a limitation). Frozen before any evaluation job.
- Noise cells of the scorecard stay on: `pose` (4.5 mm board pose error, 1 deg yaw) and `grasp` (+-6 mm grasp height), jaw mu 0.5 as the scorecard's default.
- Paired design: the same (arm, game, seed, offset draw, noise draw) is run under all three planners. N = 20 seeds per (arm, game) for the main table.
- No threshold is relaxed to make a planner pass. A planner that refuses a move is counted as a failure of that move, not removed.

## 5. Metrics (per move, then per game, then per planner, with 95 % CIs)

- knocks: any non-target piece displaced by more than 0.5 mm or toppled (the arbiter's `DISPLACED`/`PIECE_TOPPLED`, `UNTOUCHED_CONTACT`). MUST be 0. With N moves the
  95 % upper bound on the knock rate is about 3/N (rule of three), reported next to a zero.
- success: move completed, target occupied by the right piece, no abort.
- minimum neighbour clearance of the executed stream (the scorecard's bins 0.6 / 2 / 3 / 5 mm).
- placement error at rest, mm (true, not perceived); the share within 3.5 mm.
- time per move (simulated seconds) and the number of j'adoubes, with how many were needed (true offset above the trigger) and how many were spurious.
- FIDE flags raised by the arbiter (must be 0).
- CIs: paired bootstrap over seeds for differences between planners (i)-(ii), (ii)-(iii); Wilson intervals for rates.

## 6. Decision rule

(ii) becomes the default only if, on BOTH arms, it has 0 knocks, a success rate not below (i)'s lower CI, and a placement error median not above (iii)'s. If
(iii) wins on some axis, the report says so and the default is decided by main with the user. Real-robot behaviour is not part of this evaluation (the
arm is never commanded from this work); the Nov 21 replay compares the twin with the logs only.

## 7. Real-data audit (separate from the simulation study)

Every Nov 21 move or relocate that moved the arm is classified from the camera frames alone (the log's `verify` event is NOT evidence: on every completed
relocate it says `ok False` because it compares the whole board with a start position that is not on the table). Measurement tool: the repo's own
`PieceFinder`, run on the session videos' frames before the move and after the arm has cleared. Every number carries its measurement spread (several frames), because
the same queen read 1-4 mm apart across grabs. The deck contains the side and wrist frames, which show people, so it stays local and is never uploaded or committed.
