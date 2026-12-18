# CI tiers, test memory, determinism (issue #167)

**Merge gate (user decision 2026-12-05, reversing 2026-11-22): GitHub Actions. The repo is public, so hosted runners are free. `.github/workflows/tests.yml` runs on every PR into `main` (draft PRs and docs-only PRs skip the code shards through the `changes` job) and on every push to `main`; the single required check is `gate`. Local dibs CI (`tools/ci/local_fast_tier.sh`, `local/fast-tier` status) is the FALLBACK only, for when Actions is down. Do not run local CI for anything GitHub can run: the machine's resources are for work GitHub cannot do.**

## Workflows

| file | trigger | what |
|---|---|---|
| `tests.yml` | PR into main, push to main, dispatch | fast tier in 12 shards (`python ci/run_fast.py --shard I/12`), required check `gate` |
| `heavy.yml` | push to main, dispatch, PR labelled `full-ci` | matrix smoke (5 cells x 2 servo modes, one job each) + determinism + a summary job listing failing ids |
| `slow.yml` | nightly 10:00 UTC, dispatch, PR labelled `slow-ci` | slow tier: one job per `slow` file of `ci/test_tiers.txt`, junit artifact each, NON-GATING, summary table (#563) |
| `ci-run.yml` | dispatch | TEST/BUILD runner for agents: pytest selections in parallel, outputs as artifacts |
| `.github/actions/setup-ci` | (composite) | Python 3.12, cached pip, OSMesa libs, CPU torch, pinned vla-chess (the `arm` package) |

Runner: `ubuntu-latest`, 4 vCPU, 15 GB RAM, no GPU, 20 concurrent jobs for the owner account, 6 h per job. `MUJOCO_GL=osmesa` (software rendering on the CPU) is set everywhere, so tests that render (visual collision checks, wrist-camera frames used by assertions) work.

## ci-run.yml: running tests on GitHub instead of this machine

    gh workflow run ci-run.yml --ref main -f ref=<branch|sha> -f label='<agent: what>' -f timeout=120 -f max_parallel=12 -f env='IK_REAL_SERVO=0' \
        -f command='cd ik_chess && python -m pytest "tests/test_matrix_smoke.py::test_cell_move_keeps_every_invariant[stock-team27-measured-pawn_e4]" -q -rf
    python -m pytest tests/test_x.py -q'
    gh run list --workflow ci-run.yml --json databaseId,displayTitle,status   # your run: displayTitle = "ci-run <label> @ <ref>" (give `-f label=<who/what>`)
    gh run download <run-id> -D out/                     # artifacts out-job<N>-shard<M>/: run.log + everything the command wrote to $OUT_DIR

* `command`: one job per non-empty line (`#` lines ignored). Each line must be a pytest run (`python -m pytest ...`, optionally after `cd dir &&`) or a `python ci/...` / `python tools/ci/...` tool. `shards=N` repeats every line N times with `$SHARD` / `$NSHARDS` set. Any number of jobs (GitHub's limit is 256 per run); at most `max_parallel` run at once (default 12, max 16: the user's decision 2026-12-05, so a batch never takes all 20 slots and PR checks always find room); the rest queue.
* `env`: extra environment, one `KEY=VALUE` per line (flags on/off, `IK_REAL_SERVO=0`). `pip`: extra packages. `extra_paths`: extra sparse-checkout dirs. `timeout`: minutes per job, at most 360.
* Outputs: everything under `$OUT_DIR` (= `out/`) plus `run.log`, kept 14 days. The run's summary page lists each job's exit code.
* The checkout is sparse (the dirs the local gate uses). A test needing another dir: `-f extra_paths="results/foo"`.

**Allowed uses (user, 2026-12-05):** test suites, PR verification (a flag on/off as pytest runs), building artifacts and fixtures that tests need, and rendering INSIDE tests (osmesa on the CPU: visual collision checks, wrist-camera frames used by a test's assertions). **Not allowed:** design or research sweeps, training, data generation, and demo or presentation videos (those stay off GitHub). Project work only (GitHub's acceptable-use terms); never put secrets in a command or env (runs and logs of a public repo are public).

**Bit-identical comparisons (determinism, flag on/off digests) only between runs on the SAME platform: GitHub vs GitHub, never GitHub vs local.** The runner's CPU and BLAS differ from this machine's; results can differ in the last bits (see Parity below).

## Reading `gate` correctly (2026-12-05)

A DRAFT PR gets `gate` green in about 11 s WITHOUT running any test (the `changes` job skips the shards). A PR counts as tested only when its `fast (shard I/12)` jobs actually ran and passed. Mark the PR ready for review (`gh pr ready N`) to start them; read the shard conclusions, not just `gate`, before merging a re-land or any PR that touches code.

## Same SHA, different runner (#556)

The `ubuntu-latest` pool is a mix of CPUs. Measured 2026-12-08 (ci-run 48036451789 and 48048520654, all jobs "HEAD is now at" the same SHA): AMD EPYC 7763 (AVX2 only, OpenBLAS core Haswell) versus AMD EPYC 9V74, EPYC 9V45 and Intel Xeon Platinum 8573C (AVX-512, OpenBLAS core SkylakeX).
numpy's AVX-512 paths for float64 exp, log, arctan2, pow and arccos, and the OpenBLAS SkylakeX kernel (dot, matmul, solve, svd, pinv, inv; scipy's bundled OpenBLAS too) differ in the last bits; sin, cos, tanh, sqrt and MuJoCo itself do not. The simulator is chaotic in the start pose
(about 1e-9 rad changes a marginal grasp), so `test_bare_printed_pads_eject_the_pawn_gripped_on_its_collar` ("jaw closed on nothing") passed on the AVX2 machines and failed on the AVX-512 ones, identically in 3 of 3 repeats on each.
Repeats on one runner were bit-identical, so this is not in-process nondeterminism.

`.github/actions/setup-ci` therefore exports, for every workflow (tests, heavy, slow, ci-run): `NPY_DISABLE_CPU_FEATURES=AVX512F,AVX512CD,AVX512_SKX,AVX512_CLX,AVX512_CNL,AVX512_ICL,AVX512_SPR` and `OPENBLAS_CORETYPE=Haswell`.
Both are needed: either alone still gave a different grasp trajectory on the AVX-512 machines. With both, the grasp digest (chain of qpos every 100 steps) was identical on 3 AVX2 and 5 AVX-512 runners. `ik_chess/tests/test_hw_pins.py` pins numpy's digests to golden values on GitHub, so losing the pins fails the fast tier.
Every pytest session prints a `hw:` header (CPU model and flags, numpy SIMD targets, BLAS core, mujoco, libc, the pins): bucket any future flake by it. Pass `-q` and the header is hidden; use `--no-header`-free runs when you need it.
Pinned code is NOT bit-identical to an unpinned run, to a different numpy/scipy/OpenBLAS version, or to your own machine.

## Nightly jitter check (#556, tracking issue #586)

`.github/workflows/jitter.yml` (09:30 UTC and dispatch; report-only, never a required check) re-runs the fast tier with `IK_JITTER=<seed>:<amp>`, a tiny perturbation of the sim's START pose (`world.start_jitter`; unset = byte-identical, only the sim reads it), for seed 1 each night (manual dispatch defaults to seeds 1 2 3; 3 nightly seeds only after a week of seed-1 nights shows the flip rate is worth it), and compares per-test OUTCOMES with the un-jittered run (main's push `tests` run when its head SHA matches, else its own un-jittered pass) with `ci/jitter_report.py`. A test whose outcome flips has zero margin. It posts one comment on #586, only when something flips. Amplitude ladder when a night is clean: `gh workflow run jitter.yml -f amp=1e-6`, then `-f amp=1e-4`. Phase 1 compares outcomes only; millimetre spreads are not parsed.

## Parity: GitHub vs the local machine

Same Python (3.12), numpy 2.2.6, scipy 1.18.1, mujoco 3.12.0 (ci/requirements-ci.txt matches the team venv); the GitHub runner has a different CPU and BLAS, no GPU, osmesa instead of EGL, and torch is the CPU build. Differences found when the GitHub gate was first run (2026-12-05):

* Missing from the CI checkout, now added: `results/structural`, `results/pieces/reader2`, `docs/act_teleop` (the local gate's SPARSE list); CPU `torch==2.11.0`, `av`, `pyarrow`; Kripner's `vla-chess` (untracked `third_party/vla-chess`, public, pinned to 0990d84d; the `arm` package that `ik_chess/real` imports) cloned into `$VLA_CHESS` by `.github/actions/setup-ci`.
* #466 knight tests (`test_grip_creep.py[knight]`, `test_board_penetration.py[knight]`): they FAIL locally (`TrackingError: tool tip 6.6 mm off the planned path (limit 4.4 mm)`; local dibs job 11877, run with `--runxfail`) and PASS on GitHub (runs 47602974144 and 47603906792, deterministic across two jobs). The strict xfail is therefore `condition=GITHUB_ACTIONS != "true"`: unchanged and strict locally, not applied on GitHub, where the test must pass. No threshold changed. The cause is not traced: it is a platform-dependent numerical difference of a few mm in the arm's tracking on a marginal scenario. Never compare bit-identical results across the two platforms.

## Fast tier

`.github/workflows/tests.yml`: 12 shards in parallel (`python ci/run_fast.py --shard I/12`; test_session, about 13 min, is alone in its shard); the entries are in `ci/fast_tests.txt` with their measured seconds, which balance the shards. The required check is the single `gate` job (it is green when the shards passed or were legitimately skipped: draft PR, docs-only PR); set branch protection on `gate` and `beads`, not on the shard names.
Each entry runs in its own pytest process so its MuJoCo memory is freed before the next starts. A shard fails if any entry fails or collects nothing. Each shard's wall time is printed in its job summary.

Fallback, run it locally through dibs (a SimWorld is about 1 GB; per-shard RAM is in `ci/shard_mem.json`) ONLY when Actions is down:

    dibs submit --cpus 2 --mem 4G --time 20m -- env MUJOCO_GL=egl PYTHONPATH= .venv/bin/python ci/run_fast.py

Adding a test: put its path (or node id) in `ci/fast_tests.txt` with a `# seconds` estimate. Keep a shard under about 6 minutes. A test that is red on the trunk is marked
`xfail(strict=True, reason="#issue: ...")` (so it fails loudly when fixed) or left out of the fast tier and tracked in the heavy report.

## Slow tier on GitHub (`slow.yml`, #563)

Every file `ci/test_tiers.txt` marks `slow` runs, except `test_matrix_smoke.py` and `test_determinism.py`, which `heavy.yml` runs. The files are packed into at most 12 shard jobs, balanced by expected seconds (`ci/slow_durations.json` = measured GitHub wall time per file from a baseline `results.json`; files not in it use 3x their `est` in the budgets). Inside a shard each file is its own pytest run with its own timeout (3x expected, 20..300 min), `junit.xml` and `result.json`; a hung file is recorded `timeout` (rc 124), a file the shard ran out of time for is `notrun` (rc 125). The matrix is built by `python ci/slow_tier.py plan` from `ci/test_tiers.txt`, so a new slow file needs no workflow edit (rebalance now and then: `python ci/slow_tier.py durations results.json > ci/slow_durations.json`).
**Non-gating**: every job exits 0; the run summary lists each file (pass/fail/error/timeout/notrun/crashed, counts, wall time) and the first error line of each red test. Which files gate is a later decision.

    nightly 10:00 UTC (schedule, default branch only) | gh workflow run slow.yml --ref main -f ref=<sha> -f only=<path substring> -f max_parallel=6 | label a PR `slow-ci`
    gh run download <id> -n slow-summary -D slow_new/                     # results.json + summary.md
    python ci/slow_tier.py compare slow_old/results.json slow_new/results.json   # NEW / FIXED tests and file state changes; exit 1 on NEW

At most 12 shard jobs, 6 at once by default, so PR fast tiers keep their runners. Baseline and red-file issues: #563.

## Heavy tier (old dibs runner; the nightly now runs on GitHub, see above)

`ci/heavy.py` submits one dibs job per test file (every file of `ik_chess/tests`, `ik_chess/real/tests`, `tests`) and three sim games (`ik_chess/scripts/play_game.py`),
waits for them, and writes `report.md` and `heavy.json` (per-file result, seconds, peak RSS; per-game result). It holds almost no RAM itself.

    python ci/heavy.py run --out results/heavy/$(date +%F) --python .venv/bin/python
    python ci/heavy.py report --out results/heavy/2026-11-22     # rebuild the report from the files in that folder

Per-file RAM requests come from `ci/mem_budget.json` (`{"path": {"mem": "4G", "est": "10m"}}`), default 4G / 10m; size them from `dibs show ID` peaks.
New tests: add `ci/budgets/<path with / replaced by __, without .py>.json` = `{"file": "<path>", "mem": "1500M", "est": "10m"}` instead of an entry in `ci/mem_budget.json` (one file per test, so two PRs adding tests do not conflict, #418); `heavy.budget()` reads both and the directory wins. `ci/fast_tests.txt` and `ci/test_tiers.txt` use `merge=union` (`.gitattributes`): both sides' added lines are kept; `tests/test_ci_lists_no_duplicates.py` still fails on a duplicate line.
Exit code 1 if anything failed, so a wrapper can post the report. Nightly recipe (not installed by this branch; no cron was created): a user crontab line such as

    30 2 * * *  cd /path/to/chess-bot && .venv/bin/python ci/heavy.py run --out results/heavy/$(date +\%F) --python .venv/bin/python >> results/heavy/nightly.log 2>&1

then post `results/heavy/<date>/report.md` on #167 (`gh issue comment 167 --body-file ...`). The heavy tier also sets `SIMTESTS_HEAVY=1`, which enables the 10-ply determinism game.

## Test-suite memory

Cause: a `SimWorld` (MjModel + MjData + the per-robot `Clearance` and `TorqueModel` copies) is about 1 GB native memory and is cyclic garbage (world <-> skills <-> player <-> servo
hooks). CPython's collector is driven by Python object counts, not by native megabytes, so finished worlds from earlier tests piled up (+1 GB per test) until an occasional
collection. The fix is in the repo-root `conftest.py`: `gc.collect()` after every test and dropping `sys.last_*` (pytest keeps the last failed test's traceback, whose frames pin
its world). Measure with `SIMTESTS_RSS=out.log pytest ...` (one `rss_gb delta_mb nodeid` line per test) and compare with `SIMTESTS_NO_GC=1` (the old behaviour).
Numbers are in the PR description.

## Determinism

`conftest.py` sets `IK_DIRECT_BUDGET_S=1e9`: `motion.py` capped one via-pose search at 3 s of WALL-CLOCK, so a loaded machine planned a different path than an idle one (the search is
already bounded by `max_cands`). Proposed permanent fix in the planner (post on #167): drop the wall-clock cap. `ik_chess/tests/test_determinism.py` plays a short game in two fresh
interpreters with different `PYTHONHASHSEED` and compares the SHA-256 of the whole commanded joint stream and the per-ply results.

## Property harness

`ik_chess/simtest/` (see its README): randomized cases, invariants on the executed stream, a plug-in API.
