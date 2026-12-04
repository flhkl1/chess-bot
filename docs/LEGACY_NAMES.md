# Names that keep the word "extended"

User decision 2026-12-03: the 50 mm "extended" arm (+50/+50 mm links) was removed from the repo; only the long arm (+140/+150 mm, `ext:140,150`) stays. The simulator, presets, tests, defaults and the kit folder
(`hardware/so101_long_print`) no longer use the name. Old input that says "extended" fails with "the 50 mm extended arm was removed on 2026-12-03; use 'long'" (`ik_chess/ik_chess/scene.py`, test `ik_chess/tests/test_extended_arm_removed.py`).

What is left is history or somebody else's name. `tests/test_no_extended_arm_name.py` fails on any other use. It reads this table: every backticked token in the FIRST column is allowed as a path prefix or glob and as a string that exempts a line, plus the vendored `hardware/so101_long_print/upstream/` trees.
Other senses of the word (a spring "180 mm extended", "extended lattice", "extended to") are not matched by the test and are not listed.

| name, path or id | why it keeps the name | where it is used |
|---|---|---|
| `results/` | frozen result files and their text (the user: keep historical results under their old names) | every `results/**` file; includes the arm-choice study (#31), the pi0.5 retrain deck and the eval tables of 2026-11 |
| `results/pi05_extended` | the frozen output folder of the pi0.5 retrain (#39); its `overhead_long_57_b*.json` files are inputs of the long-arm dataset generator | `src/policy/long_arm/{make_deck,place_overhead,demo_media,make_final_dataset,gen_long57_colab}`, `src/policy/README.md` |
| `RESULTS.md` | the dated results log; entries describe the 50/50 arm as it was | whole file |
| `docs/LOG.md` | the dated work log | whole file |
| `rabhishek100/so101-6dof-and-extended-versions` | name of the third-party repo (Apache-2.0) whose "Extended" links the study measured | `hardware/so101_long_print/SOURCES.md`, `src/robot/arms/README.md`, `src/robot/arms/build_variants.py`, `src/robot/arms/measure_stls.py` |
| `so101_extended/SO101_extended_links_mod.stl` | file name inside that third-party repo (vendored under `upstream/`) | `hardware/so101_long_print/tools/{make_links,validate_lengthen,build_oriented}.py`, `tests/test_lengthen_link.py` |
| `archive/pi05-extended` | git tag name of the archived retrain branch | `tests/test_gpu_presets.py` |
| `pi05-extended` | branch and PR names (#40); GitHub and git history keep them | `README.md`, `hardware/so101_long_print/README.md`, `.beads` |
| `.beads/` | tracker history (issue titles and bodies) | never edited by hand |
| `hardware/so101_long_print/LENGTHENING.md` | the lengthening method is validated against the upstream design called "Extended" | same file |
| `hardware/so101_long_print/SOURCES.md` | provenance of the vendored upstream files | same file |
| `hardware/so101_long_print/BOM.md` | quotes the upstream README about its "extended build" | same file |
| `hardware/so101_long_print/tools/` | scripts and data about the upstream "Extended" links and the earlier leader study | `make_links.py`, `validate_lengthen.py`, `build_oriented.py`, `leader_droop.py`, `parts_meta.json` |
| `hardware/so101_long_print/slicer/` | OrcaSlicer and PrusaSlicer projects (binary 3MF) of the superseded +50 leader links | `1b_leader_links.3mf` (the leader stays stock) |
| `src/robot/arms/so101_extended*` | generated MJCF/URDF of the arm-choice study (#31); `build_variants.py` rebuilds them; no simulator code loads them | `src/robot/arms/{reach,plots,tradeoffs,measure_stls}.py` |
| `src/robot/arms/build_variants.py` | generator of those study models | study scripts above |
| `src/robot/arms/reach.py` | arm-choice study (#31): reach of stock vs +50/+50 vs 6-DoF | results in `results/arm_choice/` |
| `src/robot/arms/plots.py` | arm-choice study figures | same |
| `src/robot/arms/tradeoffs.py` | arm-choice study trade-offs | same |
| `src/robot/arms/measure_stls.py` | measures the third-party "Extended" STLs | same |
| `src/robot/arms/README.md` | the study text, with a "superseded" banner | same |
| `src/robot/analysis/` | the 57 mm design study (#44): the +50/+50 arm is one of its compared options (`chain.Cfg("extended", ...)`); results in `results/arm_57mm/` | scripts `plots57`, `options57`, `heat_options`, `gantry`, `all_green`, `rail`, `riser_sweep`, `stability`, `spring`, `collide*`, `make_deck`, `refine_links`, `structural/simul_loads.py` |
| `src/pieces/camera/` | overhead and diagonal camera studies that compared the stock, +50/+50 and long arms; their decks are frozen results | `deck.py`, `deck2.py`, `figs2.py`, `figs3.py`, `overhead_deck.py`, `overhead_complement.py`, `overhead_pose_validate.py`, `overhead_readme_table.py`, `complement.py`, `mount_check.py`, `save_swept.py`, `border_detector_check.py`, `README.md` (these scripts cannot rebuild the removed arm's rows) |
| `docs/SIMUL_RAIL.md` | the rail study compares stock, +50/+50 and long (frozen numbers) | same file |
| `docs/simul_rail/` | data of that study | `rail_loads.json`, `reach_rows.json`, `loads_extended.json`, `loads_extended_nopla.json` |
| `ik_chess/scripts/make_deck.py` | builds the 2026-11 eval deck from frozen result files that are tagged with the old arm | reads `results/ik_chess/` |
| `ik_chess/scripts/summarize.py` | summarises those frozen eval rows | reads `results/ik_chess/` |
| `ik_chess/docs/REPORT.md` | the dated sim report with the numbers measured on the 40 mm board | same file |
| `dataset/roboflow_kaggle_survey_20261123.json` | frozen survey data that quotes a dataset title | same file |
| `hardware/so101_long_print/PARTS.md` | names the upstream "Extended" link the forearm is cut from | same file |
| `tests/test_no_extended_arm_name.py`, `docs/LEGACY_NAMES.md` | this guard, this table, the removal test and the CI lists that name them have to say the old name | `ci/fast_tests.txt`, `ci/mem_budget.json`, `ci/budgets/` |
| `ik_chess/tests/test_extended_arm_removed.py` | tests the removal message | same file |
| `REMOVED_EXTENDED_MSG` | the constant that holds the removal message | `ik_chess/ik_chess/scene.py` |
| `startswith("extended")` | the check that raises it | `ik_chess/ik_chess/scene.py` |
