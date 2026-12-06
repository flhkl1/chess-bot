# simtest: property-test harness for the IK chess simulator

    cd ik_chess
    python - <<'PY'
    from simtest import gen_case, run_case
    res = run_case(gen_case(seed=3))          # a random legal position, move, piece set, board, scatter
    print(res.summary(), res.digest)
    PY

* `gen_case(seed, arm="extended", piece_sets=..., kinds={"castle","capture",...}, rare=10, **overrides)` -> `Case` (pure function of its arguments; `Case.to_json()` / `from_json` replay a failure).
* `run_case(case, invariants=None, gates=Gates(), clear_every=3)` -> `CaseResult(ok, violations, metrics, digest, ticks)`. The move is played by the real `Player`; a per-tick hook records the exact commanded
  stream (`StreamTrace`: time, arm, commanded and measured joints, TCP, held piece, clearance of the arm and held piece to everything else, sampled every `clear_every` ticks).
* Invariants (`simtest/invariants.py`): `move_executed`, `joint_limits` (executor tolerance 0.01 rad, actual overshoot in `metrics["max_joint_over_rad"]`), `no_collision` (clearance gate 0.6 mm = `motion.MIN_CLEAR`;
  the clock press is excluded by design), `neighbour_clearance` (the planner's own `min_clear_mm`), `no_release_dip`, `bystanders_undisturbed`, `housing_clearance` (explicit `mj_geomDistance` of the camera housing / bracket / hex-nut mount geoms to pieces, board, clock and the arm's own links: the measured housing is contype 0, invisible to MuJoCo contacts and to `Clearance.min_dist`).
* Plug in your own: `@invariant("name") def f(trace, ctx) -> list[Violation]`; `ctx` has `case`, `world`, `skills`, `player`, `result`, `gates`, `metrics`. Run a subset with `run_case(case, invariants=["no_release_dip", f])`.
* A custom generator is just a function returning `Case` objects (override `fen=`, `uci=`, `square=`, `piece_set=`, `jaw_mu=`, `offset_frac=`, or set `extra={...}` for your own knobs).
* Test sample in CI: `ik_chess/tests/test_property_sample.py` (seeds 0-1); `SIMTEST_SEEDS=0-40 pytest ik_chess/tests/test_property_sample.py` for more (heavy: dibs).
* Thresholds live in `Gates` and are never loosened to make a case pass: a violation is a finding; file an issue with the case JSON.

## Documented choices (not thresholds relaxed to pass)

* **Clock contact is excluded from `no_collision` on purpose.** The clock press makes the gripper touch the button geom (`btn_*`) and the clock body (`clock_*`) by design (clearance -1.4 to -3.5 mm in seeds 0-1). Samples whose closest pair involves those geoms are skipped (`trace.attach`); every other pair at that tick is therefore also unchecked. Press safety is covered by the clock tests.
* **Joint-limit tolerance is 0.01 rad** (`Gates.joint_tol`): the executor's own refusal threshold (`over > 0.01` in `arm.py`). The smoothed stream overshot the range by up to 6 mrad in the first sample. The actual overshoot is recorded in `metrics["max_joint_over_rad"]`; tighten `joint_tol` if the planner should hold a stricter bound.
