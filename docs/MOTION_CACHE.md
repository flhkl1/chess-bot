# Motion cache (issue #367)

Status: DESIGN NOTE + PILOT (long arm, 57 mm board). Not a bulk build. Code: `ik_chess/ik_chess/motion_cache.py` (a subclass of `Skills`; `motion.py` is not edited). Tests: `ik_chess/tests/test_motion_cache.py`.

User request (2026-11-29): "Precompute everything. Cache the IK solutions and trajectories for all 64 squares plus the pocket slots offline, so planning at runtime is just a table lookup."

**Result in one paragraph.** Planning is NOT a pure lookup, and the measurements say it cannot become one cheaply: across different moves the IK calls share no keys (c2c4, b1c3 and g1f3 after e2e4 and d2d4 reuse nothing but what they repeat inside their own move), and seeding the solver from an atlas entry neither speeds it up nor reproduces the fresh result. What does work is an EXACT memo of `Motion.ik_path`: bit-identical commanded streams, 2.1x faster on a cold first run (the planner repeats 52 % of its own IK calls inside one move), 6.6x faster when the same move is replanned (CI reruns, scorecard reruns, demos). The planner's clearance checks are untouched and now dominate what is left.

## 1. Phase 0: where the time goes

cProfile of one `Player.play` (oracle mode, seed 1, `PYTHONHASHSEED=0`), dibs jobs 7674 (main 3e46e7c1) and 7675 (PR #307 head eb711da4), `ik_chess/scripts/` configs as in the scorecard (measured piece set, team housing). The machine was loaded (20+ jobs queued), so the absolute walls are load-dependent: the same long-arm e2e4 took 186 s, 66 s and 72 s on main in three runs. The call counts and the shares are stable. Under cProfile the 2.5 M tiny `fk` calls inflate the IK share a little.

| case | main wall (s) | `ik_path` cum (s) / share | `ik_path` calls | #307 wall (s) | `ik_path` cum (s) / share | calls |
|---|---|---|---|---|---|---|
| stock e2e4, team27 | 99.5 | 62.0 / 62 % | 254 | 122.8 | 89.3 / 73 % | 243 |
| long e2e4, b57 | 194.3 | 169.3 / 87 % | 374 | 39.6 | 4.5 / 11 % | 192 |
| rail f6h5, lean B-wood board 2 | 727.2 | 530.7 / 73 % | 19495 | 733.5 | 503.1 / 69 % | 18087 |
| capture e4xd5 (team27, to a tray slot) | 119.8 | 56.2 / 47 % | 389 | 138.8 | 77.2 / 56 % | 378 |

* All eight plans succeeded. `Kin.solve` is 99.9 % of `ik_path` in every case, and inside it `res` -> `tilt_yaw` -> `fk` -> `mj_kinematics` is the finite-difference Jacobian (5 extra residuals per iteration). Long e2e4 on main: 2.49 M `fk` calls for 8732 solves = 285 per solve = about 47 iterations per solve on average, near the 60-iteration cap: failed solves (infeasible tilts, the `adapt` drift loop of up to 23 offsets) are the expensive ones. This confirms the earlier stack sample.
* #307 cuts the long e2e4 from 374 to 192 `ik_path` calls and the IK from 169 s to 4.5 s, so a cache in front of IK matters much less there. The rail case is unchanged by #307: 18-19 k `ik_path` calls per move, about 70 % of the time.
* What is left after IK is the clearance search: `mj_collision` 8-33 s (stock, long, capture) and 110-140 s (rail), plus `floor_clear`, `_mount_dist` and the executor's `mj_step` (about 7 s). None of that can be a lookup (section 2).
* Raw numbers: `~/.cache/claude-scratch/mcache/prof/{main,p307}_*.json`.

## 2. What is cached, what is a seed, what runs at runtime

Decided by main; the measurements are in section 5.

| | contents | rule |
|---|---|---|
| EXACT lookup | `Motion.ik_path(pts, yaws, tilts, q_seed, adapt)` results | a pure function of its arguments and the arm's kinematics; key holds every bit of every input |
| EXACT lookup (not built) | an IK / reach atlas per (arm, station or board model, square or slot, grasp-height step, yaw, tilt), and empty-board transit segments home <-> pre-grasp | needs the same exactness; see section 5 for why a seed-only version is not worth it |
| SEED only | anything in measured coordinates (an off-centre piece, a measured board pose) | refine from the cached solution; never used unrefined. A seed tier is NOT built: section 5 |
| RUNTIME, always | `Motion.check`, `Clearance.min_dist`, the neighbour clearance, `MIN_CLEAR = 0.6 mm`, the grasp-yaw ranking, the low-carry choice, the executor guards | a cached path is returned to the planner, which judges it against the actual position exactly as it judges a fresh one. No check skipped, no threshold added or changed |

Not a function of (from, to), so never keyed on it: neighbouring pieces, piece type and set (grasp-height table, #217), the measured piece offset (#293), the measured board surface and pose (#201), the arm's start pose (`Twin._begin` `q_start`), arm, board size, jaw friction, rail station. The memo is keyed on the IK inputs those things produce (the Cartesian points, yaws, tilts and the start seed), so each of them reaches the key through the points or the seed, and an off-centre piece gets a different key by construction (test `test_an_off_centre_piece_does_not_get_the_centre_keyed_path`).

Slots: the graveyard trays of `scene.py` / `geometry.py` (`tray_slots`, 2 sides x `tray_cols` 3 x `tray_rows` 2 per robot). Both directions, square -> slot (capture) and slot -> square (a drop, #352), are the same `place` / `pick` columns with the slot centre as target, so the memo covers them with no special case; nothing about #324's table slots was modelled in main, and no geometry is invented. The capture row of section 1 is the measured case.

## 3. Cache key, invalidation, format

`key = sha256(pts bytes, yaws, tilts, q_seed[:5], adapt)` inside a file chosen by `fingerprint = sha256(solver_code_version, kin_fingerprint)`:

* `solver_code_version`: the SOURCE text of `Motion.ik_path`, `Kin.solve`, `Kin.fk`, `Kin.tilt_yaw` (and the closed-form module when `IK_SOLVER=closed` replaced `solve`), `PATH_CLIP`, every `IK_*` environment variable, and a format number. Editing the solver invalidates; editing something else in `motion.py` (the planner around it) does not, because the cached function does not read it.
* `kin_fingerprint`: the FK pose of 5 fixed probe configurations (captures link lengths, joint axes, mounting, riser, board placement relative to the base), `LO` / `HI` (the joint limits the solver clips to), the pan axis, the rail position. A different arm, base, rail station or limit is a different file.
* A mismatch is a miss: the lookup only reads the file named by the fingerprint, and the key repeats every input. There is no "nearest" lookup anywhere. Tests: `test_every_keyed_input_invalidates` (grasp table, `PATH_CLIP`, `IK_SOLVER`, joint limits, solver source).
* Format: SQLite (WAL, autocommit, so a second process reads at once), one file per fingerprint, value = pickled `(list of 5-vectors or None, solver-call count)`. The call count is replayed so `stats["ik_calls"]` matches a fresh plan too.
* Location: `$MOTION_CACHE_DIR`, default `~/.cache/claude-scratch/motion_cache/`, never in git. Invalidate by deleting a file; stale files are harmless (never matched) and can be removed by age.
* A stored failure (`None`) is cached too: the failing solves are the expensive ones.

Not yet in the key and needed before the bulk build: the layout / board-model hash and the grasp-height table hash are covered through the points today; the atlas would also key them explicitly.

## 4. Size estimate

Measured: 275 bytes per entry (376 entries = 103 kB), 374 entries (178 distinct) per long-arm move on main, 19.5 k entries per rail move.

| | entries | disk | time to build (plans x wall per plan) |
|---|---|---|---|
| one long-arm game of 40 plies | about 8 k distinct | 2 MB | the game itself, 40 x about 70 s on main |
| all 4032 (from, to) pairs, one long-arm config, main | 4032 x about 180 = 0.7 M | 0.2 GB | 4032 x 66-72 s = about 76 CPU-hours (#307 head: about 2x faster, about 40 CPU-hours at the loaded 39.6 s) |
| same, rail f6h5-like config | 4032 x 19.5 k = 79 M | 22 GB | 4032 x 727 s = 810 CPU-hours: does not fit the 12 GB disk and is not worth building |
| 6 scorecard cells (stock team27; long team27, b35, b45, b50, b57), non-rail | about 4 M | about 1.2 GB | about 450 CPU-hours on main |
| a seed-only reach atlas (not built): 76 targets per robot x 5 tilts (|tilt| <= 15 deg) x 36 yaws x 4 grasp-height steps | 55 k cells | 3 MB per config | about 55 k solves, under an hour |

Distinct entries per move (178) are the planner's first-visit count; because moves share no keys (section 5) the totals scale with the number of plans, not with the number of squares. Building by (from, to) enumeration only pays for replays of the same moves.

## 5. Pilot results (long arm, b57, main 3e46e7c1 + this module)

Dibs jobs 7712 (timing, bit-identity), 7725 (cross-move reuse), 7745 (seed tier); test job 7673 (4 passed).

| run | wall (s) | ik_path hit / miss | commanded-stream digest |
|---|---|---|---|
| e2e4, uncached `Skills` | 66.4 (72 on rerun) | - | f0721375ad8b8e79 |
| e2e4, cache cold | 31.7 | 196 / 178 | f0721375ad8b8e79 |
| e2e4, cache warm (new Store on the same file) | 10.3 | 374 / 0 | f0721375ad8b8e79 |
| d2d4, cache warmed by e2e4 only | 29.5 | 216 / 198 | ee7ef7d3d21dd908 |
| d2d4, uncached | 65.2 | - | ee7ef7d3d21dd908 |

* Bit-identical: the SHA-256 of the whole commanded stream (`simtest.trace`) is equal with and without the cache, cold and warm. `warm.stats == fresh.stats`.
* Time per move: 66 -> 32 s cold (2.1x), 66 -> 10 s warm (6.6x). The 10 s that remain are the clearance checks and the MuJoCo execution, which are not cached by design. These are two runs under changing machine load; the ratios inside one job are the evidence, not the absolute seconds.
* `plan_descent` of one pawn at e2 (test): fresh 3.12 s, cold 3.33 s, warm 1.34 s.
* Cross-move reuse: after e2e4, d2d4 gets 216 hits of 414, which is its own repeats (e2e4 cold has 196 of 374); c2c4 194 / 399, b1c3 15 / 241. Ignoring the seed, only 1 of the misses in 6 moves had the same Cartesian points as an earlier call: moves share no IK problems.
* Seed tier, tested and rejected: re-solving the 82 distinct calls of e2e4 from an atlas seed (the first-point solution of the same points from the canonical home seed). The home seed fails on half of them (41 of 82: the solver is local, so feasibility depends on the seed); on the 41 compared, the time is equal (2.29 s vs 2.29 s), 3 results differ in whether a solution exists, and the joint results differ by 0.0018 rad median, 0.0089 rad max, only 2 of 38 equal. So a seeded refinement is neither faster nor the plan a fresh solve would have made. If the bulk build wants a seed tier, the fresh-vs-seeded difference must pass its own acceptance test first.
* Tests (all pass, job 7673): hit bit-identical to a fresh plan from a new process-level Store; a pawn placed in the cached corridor gives the same decision with and without the cache (IK from the table, clearance judged live); an off-centre piece misses; grasp table, `PATH_CLIP`, `IK_SOLVER`, joint limits, and solver source each change the key.

## 6. What the bulk build should (not) be

Main's decision (2026-11-29): no (from, to) trajectory table and no bulk build.

Recommendation to main, not decided here: do not build a (from, to) trajectory table. Instead (a) keep the exact memo and a persistent store for replay-heavy work (CI, scorecard reruns, demos, the before/after videos), (b) after #299/#307/#217/#344/#364 settle, upstream the intra-move memo into `motion.py` (an exact in-process dict is 2x for free), (c) the solver: evaluated in section 7c (an analytic Jacobian is exact but only 1.2 to 1.4x; early exit of failing solves is 1.8 to 7x but loses accepts and changes plans; the closed form changes every plan and fails the rail case).

## 7. Opt-in use for replay-heavy work, and what is covered

Covered by the exact memo: `Motion.ik_path`, and the direct `Kin.solve` calls of `Motion.reachable` and `Skills.ready_pose` (a per-solve memo installed only for the duration of those two calls; test `test_reachable_and_ready_pose_are_covered_and_exact`). Not covered: the other direct `Kin.solve` callers, if any appear later; `grep "kin.solve" ik_chess/ik_chess/motion.py` lists them.

Nothing is on by default. To use it for CI reruns, scorecard reruns and the before/after demo recordings (the same inputs run again, which is where the 6.6x of section 5 comes from):

```
cd ik_chess
MOTION_CACHE=1 python -m ik_chess.motion_cache scripts/scorecard.py --arm long --board b57 ...      # any script; prints hits / misses at exit
MOTION_CACHE=1 python -m ik_chess.motion_cache -m pytest tests/test_xyz.py -q                         # any pytest run
MOTION_CACHE=1 python -m pytest -p ik_chess.motion_cache tests/...                                    # the same, as a plugin
```
or in code `from ik_chess import motion_cache; motion_cache.enable()` (`disable()` undoes it; `CachedSkills` is the per-instance form). Files go to `$MOTION_CACHE_DIR` (default `~/.cache/claude-scratch/motion_cache/`); a changed solver, joint limit, arm, board placement or rail station is a different file, a changed input a different key (section 3). A run that should measure a fresh plan (a timing, a determinism test) must not enable it. The cache never changes a plan: the stream digest is identical with it on or off (section 5).

## 7b. Not done

Reach atlas builder and transit segments (the measurements argue against the seed tier and for exact keys only); the slot-specific build; stock arm and rail pilots of the memo; 3 more configs; any change to `motion.py`; interaction with #344's `Twin._begin(q_start)` (the key already contains the seed, but #344 must merge before "bit-identical" means anything for twins); a cap on the cache's disk size.

## 7c. Solver evaluation (main's follow-up request; measurement only, no default changed)

Code: `ik_chess/ik_chess/solver_variants.py` (`fd` = today's solver; `analytic` = the same damped-LS loop with the exact Jacobian; `analytic_stall` = `analytic` that exits once the damping passed 1e4; `closed` = the `IK_SOLVER=closed` path), `ik_chess/scripts/eval_solvers.py`, `tests/test_solver_variants.py` (2 pass). Four cases on main 3e46e7c1 (the profiled ones of section 1). Dibs 7756 7757 7758 7759 (analytic, closed), 7813 7814 7815 (analytic_stall), 7855 (rail with the planner's wall-clock search budgets off), 7884 (rail divergence trace), 7764 (tests). Raw JSON: `~/.cache/claude-scratch/mcache/solv/`.

Method: (1) an end-to-end run per variant (wall, time inside `Kin.solve`, outcome against the `fd` run), and (2) a REPLAY: every `Kin.solve` call of the `fd` run (inputs and outputs recorded) is re-solved by each variant from the SAME inputs, so the per-call differences are the solver's alone. "Accepted" is the planner's own test in `ik_path` (position error < 0.6 mm, tilt error < 2 deg, heading error < 0.07 rad). The analytic Jacobian equals `mj_jacSite` for the position rows to 6e-14 and the forward-difference Jacobian to 1.1e-3 to 1.8e-3 (rows scaled by 1000 / 60 / 12).

**Where the time goes, unprofiled** (`fd`, share = time inside `Kin.solve` / wall of the whole plan and its execution; two loaded-machine runs where available):

| case | wall (s) | IK share | `Kin.solve` calls | accepted by `ik_path` |
|---|---|---|---|---|
| stock e2e4 | 81 / 50 | 62 % / 50 % | 2748 | 329 (12 %) |
| long e2e4 | 98 / 85 | 85 % / 84 % | 8732 | 2491 (29 %) |
| rail f6h5 | 701 | 71 % | 47439 | 25966 (55 %) |
| capture e4xd5 | 115 / 109 | 43 % / 43 % | 3196 | 667 (21 %) |

Most solves FAIL, and a failed solve runs all its iterations (the cap is 60): the failing ones are the cost.

**Replay of the same solves** (seconds; speed-up over `fd` in brackets):

| case | fd | analytic | analytic_stall | closed |
|---|---|---|---|---|
| stock e2e4 | 49.5 | 34.8 (1.4x) | 7.1 (7.0x) | 42.8 (1.2x) |
| long e2e4 | 108 (85 on rerun) | 89.6 (1.2x) | 28.4 (3.0x) | 20.5 (5.3x) |
| rail f6h5 | 609 | 449 (1.4x) | 343 (1.8x) | 46.5 (13x) |
| capture | 51.5 | 37.3 (1.4x) | 8.3 (6.2x) | 37.4 (1.4x) |

**Difference of the solutions** (calls accepted by both; max over calls; joint in rad, TCP in mm) and acceptance changes:

| case | analytic: joint / TCP / acceptance flips | analytic_stall: joint / TCP / lost / gained | closed: joint / TCP / lost / gained |
|---|---|---|---|
| stock | 3.2e-3 / 0.15 / 0 | 3.2e-3 / 0.18 / 7 / 0 | 0.047 / 0.30 / 9 / 81 |
| long | 9.7e-5 / 1.6e-4 / 0 | 3.4e-3 / 0.60 / 372 (15 %) / 6 | 0.63 / 0.60 / 12 / 806 |
| rail | 6.7e-5 / 4.8e-4 / 0 | 3.6e-3 / 0.70 / 114 / 0 | 0.061 / 0.60 / 284 / 12357 |
| capture | 1.5e-6 / 5.6e-5 / 0 lost, 11 gained | 1.4e-3 / 0.18 / 5 / 11 | 0.067 / 0.57 / 9 / 113 |

**Does the plan change?** (end-to-end run of the variant against the `fd` run; "same" = same success, same clearance-search choices, grasp and path clearances equal to 0.01 mm; the place-log fields `err_in_jaws_mm`, `height_mm`, `tilt_in_jaws`, `err_released_mm` are logged at 0.01 to 0.1 mm and are listed separately.)

| case | analytic | analytic_stall | closed |
|---|---|---|---|
| stock | same, stream within 3.6e-6 rad | success, but a different path: 554 -> 609 ticks, one path clearance differs by 47.8 mm | success, clearance logs differ by up to 1.06 mm, polylines up to 0.6 mm |
| long | same success and clearances (0.0 mm); stream within 2.5e-5 rad / 0.03 mm; digest differs; one place field 0.1 mm | same plan as `analytic` (same digest); 15 % of the replayed accepts are lost, they were not needed here | success, 435 -> 436 ticks, a different path |
| capture | same success and clearances, stream within 6e-5 rad; place fields 0.01 to 0.1 mm | success, 783 -> 765 ticks, clearances equal, place fields differ | success, 783 -> 752 ticks, different path and logs |
| rail | success, but a DIFFERENT plan: 1221 -> 848 ticks, min clearance 10.45 -> 6.42 mm | success, 1221 -> 1238 ticks, different clearance-search choices | FAILS: "IK infeasible for every yaw/tilt" |

Reading, with what is and is not established:

* The exact-Jacobian solver is a valid drop-in for the solution itself (sub-micron TCP differences, no acceptance flips, same Jacobian as MuJoCo's) but only 1.2 to 1.4x faster: an iteration is dominated by Python and NumPy overhead, not by the five extra kinematics passes of the finite difference. It is not the fix for the cost.
* Cutting the iterations of failing solves is the lever (3 to 7x in replay, 1.8x on the rail), but it is not an equivalent solver: it loses 0.6 to 15 % of the solves the current one accepts, and plans change on 2 of 4 cases.
* The closed form is 1.2 to 13x faster in replay but accepts many targets the numeric solver rejects (806 to 12357 extra: its relaxation offsets), picks a different branch (up to 0.63 rad), changes every plan and fails the rail case outright.
* The rail plan changes even for the analytic solver, whose per-call results are equal to 5e-4 mm. Traced (dibs 7884): the first difference is call 0 (output differs by 1.5e-6 rad, both accepted), which seeds call 1, and every later seed carries it; the first acceptance flip is at call 73067 of 73409. The planner's wall-clock search budgets (`DIRECT_BUDGET_S`, `CLEAR_SEARCH_BUDGET_S`) are NOT the cause: with both switched off (dibs 7855) the `fd` and `analytic` digests are the same as with them on (d149b9cb... and 122fad9d...). What I have not traced is the first planner decision that branches differently. So the finding is: the plan is a chaotic function of ~1e-6 rad solver differences on the rail case, and only the unchanged solver is bit-identical.
* Decision input: there is no solver change that is both faster than 1.4x and plan-preserving in this data. A change to the solver needs its own acceptance test on plan outcomes (the rail case above is the one that breaks), and any plan-changing speed-up should land together with #307's evaluation budgets, because that is where the planner stops depending on machine speed.

## 7d. Why solves fail, and a conservative pre-check (main's second follow-up; measurement only)

Code: `ik_chess/ik_chess/solve_classify.py` (classifier, tests `tests/test_solve_classify.py`, 3 pass), `scripts/eval_failures.py`, `eval_precheck.py`, `eval_nonconv.py`, `eval_falserej.py`. Corpus = every `Kin.solve` call (inputs, outputs, calling method, time) of the baseline run of each case on main, saved under `~/.cache/claude-scratch/mcache/corp/` (digests equal to the earlier runs: stock 7f197995, long f0721375, capture ee5c77be... for the d5 capture, rail d149b9cb). Dibs 7922-7925, 7938, 7953-7957 (classification), 7939-7944, 7952, 7956 (pre-check), 7942 (false rejections), 8011 8012 (non-convergence).

A failing call = rejected by the caller's own test (`ik_path`: 0.6 mm, 2 deg, 0.07 rad; `reachable`: 1 mm, 2, 0.05; `ready_pose`: 1 mm, 3, 0.1; `_via_seeds`: position only).

**(a) Classes of the failing solves** (share of failing calls; the closed form + forward-kinematics + joint-limit check is the certificate for "a solution exists"; "out of reach" is a rigorous triangle-inequality bound):

| case | failing / calls | not converged (a solution exists) | orientation-infeasible at a reachable point | inside base footprint, point reachable | out of reach / below table / position infeasible |
|---|---|---|---|---|---|
| stock e2e4 | 2419 / 2748 | 3.3 % (1.4 s of 41 s) | 5.4 % (3.0 s) | 91.3 % (36.6 s) | 0 |
| long e2e4 | 6241 / 8732 | 9.1 % (5.7 s of 63 s) | 90.9 % (56.8 s) | 0 | 0 |
| capture | 2529 / 3196 | 4.5 % (1.9 s of 45 s) | 8.2 % (4.4 s) | 87.3 % (38.2 s) | 0 |
| rail f6h5 | 22793 / 50634 | 56.7 % (271 s of 484 s) | 43.3 % (212 s) | 0 | 0 |

No failing call was out of reach by the envelope (bound 0.448 m stock, 0.736 m long); the envelope pre-check (P1) rejects nothing. The "inside base" calls (target within 50 mm of the pan axis, position reachable, no in-band pose) are the transits near the parking pose: 174 distinct targets repeated about 13 times each in the adapt loops.

**Non-converged solves are a basin problem, not an iteration cap.** For the targets with a certified solution, the numeric solver from the SAME seed with 4x the iterations converges for 0 of 400 on the rail case (25 of 214 on the long e2e4), and from the closed-form solution as the seed for 399 of 400 (150 of 214). The median joint distance between the planner's seed and the certified solution is 3.75 rad (rail) and 0.43 rad (long): the solution sits on another branch of the wrist, which a damped-LS continuation from this seed does not reach. (Not traced: which joint carries the 3.75 rad.)

**(c) Does a failed output seed a later solve? No.** Over the four corpora, 0 failed outputs reappear as the seed of any later call. In the code: `ik_path` advances its seed only on an accepted solve, `reachable` and `ready_pose` use fixed seeds, and only `_via_seeds` uses an output at all, accepting it on position error alone (< 1 mm) with no tilt or heading test, so a pre-check there may reject only on position. A pre-check that returns the solver's own miss tuple therefore leaves the seed chain unchanged.

**(b) Are the far-corner reach refusals real? (#345 cells, dibs 7660-7663 refusals re-analysed independently of the iterative solver; dibs 7927, 8031-8037; planner code of branch rail-fixed-station 741eaa7c, read only.)** All 18 refused cells: 57 mm board in spot 0 (a8 at dx -160 dy -5, dx -170 dy -5 and -10; h1 at dx -160 dy -25, -30, -35) and board 4 (a1 at dx -160 dy -5 to -35 and dx -170 dy -30, -35; h8 at dx -160 dy -5, dx -170 dy -5, -10). For every (grasp-height step, stand-off, tilt <= 15 deg, jaw heading) the planner tries (1440 combinations per cell) the closed form + forward-kinematics + joint-limit check looks for a pose in the acceptance band at the grasp point, then for a descent column (all tops and the planner's leans).
* **16 of 18 refusals are real.** No combination has any in-band pose at the grasp point (a 1-in-12 sample of the failing combinations was classified: all ORIENTATION_INFEASIBLE at a position that is reachable, plus 5 to 55 POSITION_INFEASIBLE for the h1 cells 83 to 92 mm from the pan axis). They are not solver failures; the far-corner reach limit at 15 deg tilt stands for them.
* **2 of 18 are marginal, and the solver, not the geometry, decides them:** a8 (57 mm board, spot 0, dx -160, dy -5, 618 mm) and h8 (board 4, dx -160, dy -5, 618 mm). Each has 6 complete closed-form columns (tilt 15 deg, lean 15 deg at the top, heading about 100 deg / 210 deg, position exact) but every one uses 1.9 deg of the 2.0 deg tilt tolerance and 0.06 of the 0.07 rad heading tolerance, and `ik_path` fails on all 6 even when seeded with the closed-form top solution (0 of 6): the weighted least-squares solver minimises toward the exact pose and does not return the in-band edge pose. The same cells one step further (dy -10, 614 mm) are reachable in the planner. So the pessimism is about 2 deg of tilt on two cells, not a missing region.
* Controls (reachable in 7660 / 7663: a8 at dx -160 dy -10, h8 at dx -170 dy -15) show 204 and 45 closed-form columns, and `ik_path` from the planner's seed finds 92 and 22, so the check does not simply refuse everything.
* The first version of the column check ignored the planner's leans and wrongly reported no column for the controls; the lean-aware version (`reach_refusals3.py`, scratch) is what the numbers above come from. Scratch scripts: `~/.cache/claude-scratch/mcache/reach_refusals*.py`.

**(d) Conservative pre-check: not safe, and not faster.** P1 = beyond the envelope; P2 = the closed form finds no in-band pose over a grid of the band (3x3 corners or 5x5, optionally with 0.55 mm position slack because an accepted solution may sit on a joint limit with up to 0.6 mm error). Gate: zero rejected calls that the current solver accepts, and identical digests.

| case | P1 rejects | P2 3x3: false rejections / failing calls rejected | P2 with slack: false rejections |
|---|---|---|---|
| stock e2e4 | 0 | 9 / 96.7 % | **0** |
| long e2e4 | 0 | 50 / 91.1 % | 30 (8 with the 5x5 grid) |
| capture | 0 | 9 / 95.5 % | 9 |
| rail f6h5 | 0 | 327 / 43 % | (later grids returned "reject everything" on the rail kin: an artefact I did not trace; not used) |

Only the stock case passes the gate, and there the end-to-end digest is identical (7f197995063225d0, 2338 of 2748 calls rejected) but the plan takes 247 s against 63 s: a rejection costs about 63 closed-form evaluations (about 90 ms), a failing solve about 17 ms. A pre-check that has to be this careful costs more than the solves it avoids; `eval_falserej.py` shows the false rejections are accepted solutions on a joint limit (lift and wrist-flex margins 0.0, position error 0.35 to 0.5 mm) that an exact closed form cannot represent. The repeats (13 calls per distinct failing target) are already removed by the exact memo of section 5, with no certificate needed. Digests on long, rail and capture were not compared because the gate fails there. No default changed.

**(e) Compiled version: not measured.** `numba` and `cython` are not in the venv (`import numba` fails), so per the instruction nothing was installed. A compiled solver would also have to reimplement MuJoCo's forward kinematics, which cannot be bit-identical to `mj_kinematics`.

## 7e. Closed-form seeding (flag, default off) and a numba port (throwaway venv)

**Closed-form seeding.** `solver_variants.solve_cf_seed` / `enable_cf_seed()` (or `MOTION_CF_SEED=1 python -m ik_chess.motion_cache ...`): when the closed form finds a pose within the joint limits at the target (exact pose, then the corners of the acceptance band), the unchanged damped-LS solve starts from it, otherwise from the caller's seed. Not installed unless asked (test `test_closed_form_seeding_is_off_by_default...`, fd 21 of 30 vs seeded 29 of 30 far-seed targets). It changes plans, so it is an algorithm change for the planner's gate under #307's evaluation budgets, with a before/after video. Dibs 8055-8058.

| case | failing solves, e2e (fd -> cf_seed) | replay failing (fd -> cf) | accepted only by cf / lost | solve s, e2e (fd -> cf) | plan outcome |
|---|---|---|---|---|---|
| stock e2e4 | 2419 -> 2335 | 2419 -> 2338 | 81 / 0 | 59 -> 90 | ok; same ticks; min clearance 2.074 -> 2.042 mm; place error up to 1.0 mm, one path clearance 1.06 mm different |
| long e2e4 | 6241 -> 4803 | 6241 -> 5949 | 300 / 8 | 158 -> 68 | ok; 435 -> 436 ticks; min clearance 31.94 -> 31.917 mm |
| capture | 2529 -> 2419 | 2529 -> 2416 | 113 / 0 | 61 -> 75 | ok; 783 -> 752 ticks; min clearance unchanged 15.984 mm |
| rail f6h5 | 20153 -> 13233 | 20153 -> 8964 | 11190 / 1 | 577 -> 321 (wall 786 -> 598 s) | ok; 1221 -> 1051 ticks; min clearance 10.45 -> 5.71 mm; clearance-search choices differ |

Accepted solves differ from the current ones by 1e-3 rad median (TCP 0.10 to 0.20 mm median, 0.39 mm max). Reading: it removes 4 to 56 % of the failing solves and helps most where the solver gets stuck in a branch (rail replay 581 -> 262 s, 2.2x; long 138 -> 109 s), but the extra closed-form evaluations on the many targets with no solution cost more than they save on the stock arm (solver seconds 59 -> 90 and 61 -> 75), and the planner then explores more (rail 44369 -> 65027 solves). Every plan changes; on rail the minimum clearance drops from 10.45 to 5.71 mm. Wall times are from a loaded machine; the solve-second and call counts are the stable numbers.

**numba, outside the project.** A throwaway venv (`python3.12 -m venv`, pip: numpy 2.2.6 = the project's, numba 0.68.1; 288 MB; deleted afterwards, nothing added to the project) ran a port of the SAME algorithm (damped LS, forward-difference Jacobian, same constants; forward kinematics as a product of exponentials of the model's joint axes, equal to MuJoCo's to 3e-15; 5x5 LU solve) over every recorded solve (dibs 8059-8062, corpus `.npz` from `scripts/extract_corpus_npz.py`):

| case | python s | numba s (compile 7.7 s extra) | speed-up | max joint diff (rad) | acceptance flips |
|---|---|---|---|---|---|
| stock | 41.6 | 3.2 | 12.9x | 4.6e-9 | 0 of 2748 |
| long | 69.1 | 8.8 | 7.8x | 9.8e-9 | 0 of 8732 |
| capture | 45.1 | 3.2 | 14.2x | 4.6e-9 | 0 of 3196 |
| rail | 519.8 | 31.9 | 16.3x | 0.012 (p99 5e-11) | 0 of 50634 |

**Not bit-identical**: 0 calls equal to the last bit (MuJoCo's `mj_kinematics` and a hand-written chain round differently, and the 5x5 solve is not LAPACK), the median difference is 1e-11 rad. But the rail plan is chaotic in 1e-6 rad differences (section 7c), so a numba solver changes plans exactly as the analytic Jacobian did: it is a plan-changing speed-up for the planner's gate, not a drop-in. To make the numba port bit-identical one would have to keep MuJoCo's forward kinematics, which numba cannot call. Adding numba to the project is the user's decision.

## 7f. Solver comparison on main ef285f05 (#307 merged: evaluation budgets), no default changed

Tree: main ef285f05 merged into this branch (bc0866ad); `eval_solvers.py CASE OUT analytic,analytic_stall,cf_seed,cf_fallback,closed`; dibs 8165 (stock), 8166 (capture), 8167 (long), 8168 (rail). `cf_fallback` = the current solver first, closed-form seeding only after a rejected solve (`solver_variants.solve_cf_fallback`). numba is not included (the user has not answered). Capture and long ran on 11-30 12:24 to 12:46, stock and rail on 12-01 after the reboot, on a loaded machine: the wall and solver seconds of stock and rail are NOT reliable, so read the call counts, plan identity, accepted % and clearance first. "Accepted %" = solves accepted by `ik_path`'s test over all solves of the move. Bit-identical = the SHA-256 of the whole commanded stream equals the `fd` run's.

| case / variant | solves | accepted % | min clearance (mm) | plan bit-identical to fd | ticks | ok | solver s (wall s) |
|---|---|---|---|---|---|---|---|
| **stock** fd | 2748 | 12.0 | 2.074 | - | 554 | yes | 32.0 (53.1) |
| analytic | 2748 | 12.0 | 2.074 | no (same to 0.01 mm) | 554 | yes | 33.0 (61.1) |
| analytic_stall | 2755 | 11.9 | 2.074 | no (different path) | 609 | yes | 6.7 (35.5) |
| cf_seed | 2727 | 14.4 | 2.042 | no | 554 | yes | 79.0 (105.5) |
| cf_fallback | 2727 | 14.4 | 2.074 | **yes** | 554 | yes | 114.8 (139.7) |
| closed | 2730 | 14.0 | 2.042 | no | 552 | yes | 24.7 (41.1) |
| **long** fd | 8489 | 27.6 | 31.94 | - | 435 | yes | 119.8 (139.9) |
| analytic | 8489 | 27.6 | 31.94 | no (same to 0.01 mm) | 435 | yes | 84.9 (104.5) |
| analytic_stall | 7711 | 27.6 | 31.94 | no (same to 0.01 mm) | 435 | yes | 23.7 (44.1) |
| cf_seed | 6856 | 29.9 | 31.917 | no | 436 | yes | 75.6 (88.6) |
| cf_fallback | 7689 | 29.6 | 31.94 | **yes** | 435 | yes | 134.3 (147.4) |
| closed | 6762 | 30.9 | 31.917 | no | 436 | yes | 12.6 (24.9) |
| **capture** fd | 3196 | 20.9 | 15.984 | - | 783 | yes | 45.6 (103.4) |
| analytic | 3193 | 21.2 | 15.984 | no (same to 0.01 mm) | 783 | yes | 34.2 (91.8) |
| analytic_stall | 3198 | 21.1 | 15.984 | no (same to 0.01 mm) | 765 | yes | 8.1 (62.8) |
| cf_seed | 3360 | 29.0 | 15.984 | no | 752 | yes | 75.3 (122.8) |
| cf_fallback | 3163 | 24.2 | 15.984 | **yes** | 783 | yes | 122.2 (182.0) |
| closed | 3363 | 28.7 | 15.984 | no | 752 | yes | 35.1 (81.9) |
| **rail** fd | 38462 | 55.7 | 10.45 | - | 1221 | yes | 216.6 (397.5) |
| analytic | 51016 | 53.1 | 6.42 | no (different plan) | 848 | yes | 206.0 (375.7) |
| analytic_stall | 47035 | 55.9 | 10.91 | no (different plan) | 1238 | yes | 96.4 (215.3) |
| cf_seed | 42587 | 78.8 | 5.71 | no | 1051 | yes | 76.0 (218.0) |
| cf_fallback | 36728 | 78.6 | 7.617 | no | 1051 | yes | 125.7 (252.0) |
| closed | 41650 | 79.5 | 26.382 | no | 588 | **no: IK infeasible for every yaw/tilt** | 7.6 (128.6) |

Replay of the recorded `fd` solves (same inputs through each variant; seconds in the same job as `fd`, whose time is in brackets): long 87 / 27 / 144 / 245 / 29 s against 122 (analytic / analytic_stall / cf_seed / cf_fallback / closed); capture 34 / 8 / 77 / 132 / 40 against 48; stock 40 / 7 / 83 / 126 / 43 against 46; rail 137 / 146 / 283 / 1117 / 141 against 236. The rail `cf_fallback` replay row (zero extra accepts, 1117 s) contradicts its end-to-end run (78.6 % accepted) and is unexplained; I did not trace it, so only its end-to-end row is used. Accepted-only-by-variant / lost in replay: analytic 0 / 0 on stock, long and rail, 11 / 0 on capture; analytic_stall lost 7 (stock), 372 (long), 5 (capture), 114 (rail); cf_seed gained 81, 237, 113, 9141 and lost 0, 8, 0, 1.

**Does #307 change any variant's outcome against the pre-#307 numbers (7c, 7e)?** No, for every variant and case: the `fd` stream digest is the same as before (stock 7f197995, long f0721375, capture ee5c77be, rail d149b9cb), and so are every variant's success, ticks and minimum clearance (analytic rail 1221 to 848 and 6.42 mm; analytic_stall rail 1238 and 10.91 mm; cf_seed 1051 and 5.71 mm; closed fails rail with the same message). What #307 changed is the work: solves of `fd` long 8732 to 8489, rail 44369 to 38462 (stock and capture unchanged), so the solver is asked fewer questions on the two big cases, with the same plans.

Reading:
* `cf_fallback` leaves every solve accepted today alone and gives a bit-identical plan on stock, long and capture, but it is the slowest variant (it solves twice on every miss, and most misses have no closed-form solution) and on rail it changes the plan (1221 to 1051 ticks, 7.6 mm clearance), because retries that now succeed open different candidates. It does raise the accepted solves on rail from 55.7 % to 78.6 %.
* `analytic_stall` is the largest saving of solver time (2.2x on rail, 4.8 to 5.6x on the others) but changes plans on stock and rail and loses accepted solves; `analytic` is exact but 1.2 to 1.4x; `closed` fails rail; `cf_seed` changes every plan and lowers rail clearance.
* Recommendation: change no solver default now. If a speed-up is wanted it should be the compiled port of the same algorithm (numba, 8 to 16x in the replay, 0 acceptance flips, section 7e; the user decides), judged by the full gate with a before/after video, because every plan-changing variant here moves the rail plan; `cf_fallback` is the only variant that keeps three of four plans bit-identical, but it costs time and still moves the rail plan.

## 8. Literature (each checked against Crossref or the publisher page on 2026-11-29)

* Phillips, Cohen, Chitta, Likhachev, "E-Graphs: Bootstrapping Planning with Experience Graphs", RSS 2012, doi 10.15607/rss.2012.viii.043. Reuse: plan with a graph of earlier paths and repair only where the new problem differs. Our analogue is the fallback (cached path judged by the live checks, else the normal planner).
* Berenson, Abbeel, Goldberg, "A robot path planning framework that learns from experience", ICRA 2012, doi 10.1109/icra.2012.6224742 (Lightning): retrieve-and-repair races a library path against planning from scratch.
* Coleman, Sucan, Moll, Okada, Correll, "Experience-based planning with sparse roadmap spanners", ICRA 2015, doi 10.1109/icra.2015.7139284 (Thunder): bounded-size experience database. Relevant to the size limit in section 4.
* Stolle, Atkeson, "Policies based on trajectory libraries", ICRA 2006, doi 10.1109/robot.2006.1642212, and Jetchev, Toussaint, "Fast motion planning from experience: trajectory prediction for speeding up movement generation", Autonomous Robots 2013, doi 10.1007/s10514-012-9315-y: trajectory libraries indexed by task parameters. They need a similarity metric on the task, which our measured offsets, neighbours and seeds break; this matches the section 5 finding that exact keys do not transfer between moves.
* Zacharias, Borst, Hirzinger, "Capturing robot workspace structure: representing robot capabilities", IROS 2007, doi 10.1109/iros.2007.4399105 (capability maps), and Vahrenkamp, Asfour, Dillmann, "Robot placement based on reachability inversion", ICRA 2013, doi 10.1109/icra.2013.6630839: precomputed reachability over the workspace. This is the precedent for the reach atlas (per square and slot, per tilt and yaw), which tells whether a pose is reachable and gives seeds, not a trajectory.
* Chess robots: Zhang, de Winter, Dodou, Seyffert, Eisma, "An open-source reproducible chess robot for human-robot interaction research", Frontiers in Robotics and AI 12 (2025), doi 10.3389/frobt.2025.1436674, computes joint configurations with IKFast and plans with RRTConnect between waypoints at runtime (Section 3.3): no per-square table. Gambit (Matuszek et al., ICRA 2011, doi 10.1109/icra.2011.5980528) exists, but its motion-planning method could not be read (the PDF was unavailable), so nothing is claimed about it. No published chess robot found precomputes per-square trajectories; this is a negative result of a limited search (3 queries), not a survey.

What we reuse: the retrieve / validate / fall back structure of Lightning and E-Graphs (the cache never replaces a check), the capability-map idea for a future reach atlas, and IKFast-style closed-form IK as the real fix for the solver cost (our `ik_closed.py` already has one).
