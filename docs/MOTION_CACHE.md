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
* What is left after IK is the clearance search: `mj_collision` 13-33 s (stock, long, capture) and 110-140 s (rail), plus `floor_clear`, `_mount_dist` and the executor's `mj_step` (about 7 s). None of that can be a lookup (section 2).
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

Recommendation to main, not decided here: do not build a (from, to) trajectory table. Instead (a) keep the exact memo and a persistent store for replay-heavy work (CI, scorecard reruns, demos, the before/after videos), (b) after #299/#307/#217/#344/#364 settle, upstream the intra-move memo into `motion.py` (an exact in-process dict is 2x for free), (c) attack the solver itself, which is 47 iterations of a finite-difference Jacobian per solve: an analytic Jacobian or the existing `IK_SOLVER=closed` path (not evaluated here), and early exit on infeasible `adapt` offsets. None of these three was tested beyond (a).

## 7. Not done

Reach atlas builder and transit segments (the measurements argue against the seed tier and for exact keys only); the slot-specific build; stock arm and rail pilots of the memo; 3 more configs; the `ready_pose` / `reachable` solves that call `Kin.solve` directly (not covered by the `ik_path` memo); any change to `motion.py`; interaction with #344's `Twin._begin(q_start)` (the key already contains the seed, but #344 must merge before "bit-identical" means anything for twins).

## 8. Literature (each checked against Crossref or the publisher page on 2026-11-29)

* Phillips, Cohen, Chitta, Likhachev, "E-Graphs: Bootstrapping Planning with Experience Graphs", RSS 2012, doi 10.15607/rss.2012.viii.043. Reuse: plan with a graph of earlier paths and repair only where the new problem differs. Our analogue is the fallback (cached path judged by the live checks, else the normal planner).
* Berenson, Abbeel, Goldberg, "A robot path planning framework that learns from experience", ICRA 2012, doi 10.1109/icra.2012.6224742 (Lightning): retrieve-and-repair races a library path against planning from scratch.
* Coleman, Sucan, Moll, Okada, Correll, "Experience-based planning with sparse roadmap spanners", ICRA 2015, doi 10.1109/icra.2015.7139284 (Thunder): bounded-size experience database. Relevant to the size limit in section 4.
* Stolle, Atkeson, "Policies based on trajectory libraries", ICRA 2006, doi 10.1109/robot.2006.1642212, and Jetchev, Toussaint, "Fast motion planning from experience: trajectory prediction for speeding up movement generation", Autonomous Robots 2013, doi 10.1007/s10514-012-9315-y: trajectory libraries indexed by task parameters. They need a similarity metric on the task, which our measured offsets, neighbours and seeds break; this matches the section 5 finding that exact keys do not transfer between moves.
* Zacharias, Borst, Hirzinger, "Capturing robot workspace structure: representing robot capabilities", IROS 2007, doi 10.1109/iros.2007.4399105 (capability maps), and Vahrenkamp, Asfour, Dillmann, "Robot placement based on reachability inversion", ICRA 2013, doi 10.1109/icra.2013.6630839: precomputed reachability over the workspace. This is the precedent for the reach atlas (per square and slot, per tilt and yaw), which tells whether a pose is reachable and gives seeds, not a trajectory.
* Chess robots: Zhang, de Winter, Dodou, Seyffert, Eisma, "An open-source reproducible chess robot for human-robot interaction research", Frontiers in Robotics and AI 12 (2025), doi 10.3389/frobt.2025.1436674, computes joint configurations with IKFast and plans with RRTConnect between waypoints at runtime (Section 3.3): no per-square table. Gambit (Matuszek et al., ICRA 2011, doi 10.1109/icra.2011.5980528) exists, but its motion-planning method could not be read (the PDF was unavailable), so nothing is claimed about it. No published chess robot found precomputes per-square trajectories; this is a negative result of a limited search (3 queries), not a survey.

What we reuse: the retrieve / validate / fall back structure of Lightning and E-Graphs (the cache never replaces a check), the capability-map idea for a future reach atlas, and IKFast-style closed-form IK as the real fix for the solver cost (our `ik_closed.py` already has one).
