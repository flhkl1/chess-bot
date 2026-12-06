# CI tiers, test memory, determinism (issue #167)

**Merge gate (user decision 2026-11-22, "force local tests rather than remote"): the commit status `local/fast-tier`, posted by `tools/ci/local_fast_tier.sh <sha>` (dibs, this machine). `.github/workflows/tests.yml` is manual only (`workflow_dispatch`): it no longer runs on PRs or pushes and spends no Actions minutes. `beads.yml` is the team's and unchanged.**

## Fast tier (the same shards, as a hosted workflow by hand or through the local script)

`.github/workflows/tests.yml`: is MANUAL ONLY now (workflow_dispatch; the merge gate is the local `local/fast-tier` status from `tools/ci/local_fast_tier.sh`). The old triggers were pull requests into `main` (and the retired `nov21-int`) and pushes to them. Ubuntu, no GPU, `MUJOCO_GL=osmesa`, pip cached.
Five shards (test_session, about 13 min, is alone in one) run in parallel (`python ci/run_fast.py --shard I/5`); the entries are in `ci/fast_tests.txt` with their measured seconds, which balance the shards.
Each entry runs in its own pytest process so its MuJoCo memory is freed before the next starts. A shard fails if any entry fails or collects nothing.

Required status checks to set in the repo (branch protection for `main`; none are required while Actions is manual-only): `fast (shard 0/5)` ... `fast (shard 4/5)` (the workflow is `tests`).

Per-shard RAM for the local script (`tools/ci/local_fast_tier.sh`) is in `ci/shard_mem.json`: shard 4 (test_session, peak 4.2 GB) asks 5G, the rest 3G.

Run it locally (small footprint per entry, but a SimWorld is about 1 GB: use dibs):

    dibs submit --cpus 2 --mem 4G --time 20m -- env MUJOCO_GL=egl PYTHONPATH= .venv/bin/python ci/run_fast.py

Adding a test: put its path (or node id) in `ci/fast_tests.txt` with a `# seconds` estimate. Keep a shard under about 6 minutes. A test that is red on the trunk is marked
`xfail(strict=True, reason="#issue: ...")` (so it fails loudly when fixed) or left out of the fast tier and tracked in the heavy report.

## Heavy tier (nightly, through dibs)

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
