# Presentations (feh slide decks)

Every subproject reports its results as a deck of PNG slides with one caption file per slide. This page lists them all.
Back to the [project README](../README.md#subprojects). Numbers behind each deck are in [RESULTS.md](../RESULTS.md).

**Open a deck** (from the deck's `feh/` folder; slides sort by file name, `c` toggles the caption, `q` quits):

```bash
cd <deck folder> && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png *.jpg 2>/dev/null
```

(If a folder has no `.jpg`, drop that glob.) The print kit has its own command, see its row.

**Committed or local-only.** Committed decks are in git, so they exist in every clone of `main`. Local-only decks are
gitignored because they show YouTube video frames or Kripner's frames (the repo is private, but we keep those slides out
of git). Regenerate a local-only deck on the machine that has the data, from the repo root with `source setup/env.sh`.
The local-only decks below currently exist in the `chess-bot-pieces` worktree
(`/home/andrew/berkeley/cs180/final_project/chess-bot-pieces`, branch `f-run`) on the user's laptop.

## Decks on main

| Subproject (issue) | Deck folder | Committed? | Slides | Overview slide | Open it | Regenerate |
|---|---|---|---|---|---|---|
| Arm choice ([#31](https://github.com/flhkl1/chess-bot/issues/31)) | [`results/arm_choice/feh/`](../results/arm_choice/feh/) | committed | 11 | `01-01_overview.png` | standard command | the generators `plots.py`, `tradeoffs.py` and `measure_stls.py` were removed with the 50/50 arm on 2026-12-03 (git history has them); the deck is frozen |
| 57 mm squares and the long arm ([#31](https://github.com/flhkl1/chess-bot/issues/31), PR #44) | [`results/arm_57mm/feh/`](../results/arm_57mm/feh/) | committed | 15 PNG | `01-01_overview.png` | standard command | see the RESULTS.md entry "57 mm squares" |
| Structural verification ([#53](https://github.com/flhkl1/chess-bot/issues/53), PR #54) | [`results/structural/feh/`](../results/structural/feh/) | committed | 17 files in the folder | `01-01_overview.png` | standard command | see `src/robot/analysis/structural/README.md` |
| Print kit ([#32](https://github.com/flhkl1/chess-bot/issues/32)) | [`results/print_kit/feh/`](../results/print_kit/feh/) | committed | 25 | `00_overview.png` | `cd results/print_kit/feh && feh -F -Z --sort name --caption-path captions` | `python hardware/so101_long_print/tools/make_tables.py .` and `python hardware/so101_long_print/tools/render_parts.py .` |
| Board geometry from two cameras ([#35](https://github.com/flhkl1/chess-bot/issues/35)) | [`results/board_geometry/feh/`](../results/board_geometry/feh/) | committed | 11 (5 PNG + 6 JPG overlays) | `01_overview.png` | standard command | `python src/robot/plot_geometry.py results/board_geometry` (after `run_geometry_mc.py`, `board_geometry_render.py`) |
| On-scene metrology: board and piece sizes ([#90](https://github.com/flhkl1/chess-bot/issues/90)) | [`results/scene_metrology/feh/`](../results/scene_metrology/feh/) | committed | see folder | `01_overview.png` | standard command | `python ik_chess/scripts/metrology_deck.py results/scene_metrology/feh --evals ...` (see docs/scene_metrology.md) |
| Camera placement and diagonal camera pose ([#20](https://github.com/flhkl1/chess-bot/issues/20)) | [`results/pieces/camera/feh/`](../results/pieces/camera/feh/) | committed | 19 | `00_overview_answer.png` | standard command | `python src/pieces/camera/deck.py`, then `python src/pieces/camera/deck2.py` (plot slides come from `figs.py`, `figs2.py`, `figs3.py`) |
| Camera placement: overhead camera algorithm and diagonal camera pose ([#20](https://github.com/flhkl1/chess-bot/issues/20)) | [`results/pieces/camera/feh/`](../results/pieces/camera/feh/) | committed | 32 | `00_overview.png` | standard command | `python src/pieces/camera/overhead_pose_validate.py`; `overhead_complement.py` and `overhead_deck.py` (slides 00-12) were removed with the 50/50 arm on 2026-12-03 (git history has them), so those slides are frozen; the earlier diagonal-camera slides `d*` come from `deck.py`, `deck2.py`, `figs*.py` |
| Wrist probe and uncertainty ([#21](https://github.com/flhkl1/chess-bot/issues/21)) | [`results/pieces/probe/feh/`](../results/pieces/probe/feh/) | committed | 10 | `00_overview.png` | standard command | `python src/pieces/probe/make_deck.py` |
| Stock leader, long follower ([#75](https://github.com/flhkl1/chess-bot/issues/75)) | [`results/leader_stock/feh/`](../results/leader_stock/feh/) | committed | 13 (00-12; 10-12 are video frames) | `00_overview.png` | `cd results/leader_stock/feh && feh --caption-path captions --draw-filename --scale-down --auto-zoom --image-bg black -g 2300x1450 [0-9]*.png` | `python src/robot/arms/leader_stock/plots.py` (after `plan_operator.py`, `replay_leader.py`, `analysis_*.py`, `real_data.py`; see [LEADER_STOCK.md](LEADER_STOCK.md)) |
| Piece recognition, stress tests of the per-square approach ([#9](https://github.com/flhkl1/chess-bot/issues/9), [#16](https://github.com/flhkl1/chess-bot/issues/16)) | `results/pieces/real/stress/feh/` | **local-only** (shows ChessQ / Fenit / ChessReD photos) | 19 | `01-01_overview.png` | standard command | `python src/pieces/real/stress/deck_t1.py && python src/pieces/real/stress/deck_t46.py && python src/pieces/real/stress/deck_main.py && python src/pieces/real/stress/deck_ends.py` (order from the scripts' docstrings) |
| Piece recognition, multiset dataset and ViT ([#9](https://github.com/flhkl1/chess-bot/issues/9), [#17](https://github.com/flhkl1/chess-bot/pull/17)) | `results/pieces/real/multiset/feh/` | **local-only** (YouTube frames) | 14 | `01-01_overview.png` | standard command | `python src/pieces/multiset/deck_multiset.py`, then `deck_multiset2.py`, then `deck_multiset3.py` |
| Overhead / Kripner king test ([#13](https://github.com/flhkl1/chess-bot/issues/13)) | `results/pieces/real/overhead/feh/` | **local-only** (Kripner's frames) | 10 | `01-01_overview.png` | standard command | `python src/pieces/overhead/deck.py`; slide 08 (F run) comes from `python src/pieces/overhead/f_report.py <results folder> [label]` |
| Rules layer / move reader ([#7](https://github.com/flhkl1/chess-bot/issues/7)) | `results/pieces/real/rules/feh/` | **local-only** (video frames) | 6 | `01-01_overview.png` | standard command | `python src/pieces/rules/deck.py` |

## Decks on branches (work in progress)

| Subproject (issue, PR) | Branch / where | Committed? | Slides now | Overview slide | Open it | Regenerate |
|---|---|---|---|---|---|---|
| Harvest from video ([#27](https://github.com/flhkl1/chess-bot/issues/27), PR #29) | branch `harvest`, worktree `chess-bot-harvest`: `results/pieces/harvest/feh/` | local-only (YouTube frames) | 5 | `00_overview.png` | standard command | `python src/pieces/harvest/deck.py` |
| Harvest at scale ([#27](https://github.com/flhkl1/chess-bot/issues/27), PR #42) | branch `harvest-scale`, worktree `chess-bot-harvest2`: `results/pieces/harvest2/feh/` | local-only (YouTube frames) | empty until the first new sources are processed | to be named | `feh -F -D 8 results/pieces/harvest2/feh/*.png` | `python src/pieces/harvest/build_manifest.py && python src/pieces/harvest/deck.py` |
| YOLO models ([#9](https://github.com/flhkl1/chess-bot/issues/9), PR #19) | branch `yolo`, worktree `chess-bot-yolo`: `results/pieces/yolo/feh/` | local-only (YouTube frames); not built yet | 0 | `00` (the builder's overview) | standard command | `python src/pieces/yolo/deck.py --tag s` |
| IK-only chess player, sim ([#28](https://github.com/flhkl1/chess-bot/issues/28), PR #33) | branch `ik-chess`: `results/ik_chess/feh/` | committed on that branch | 29 images (counted on `origin/ik-chess`, 2026-11-18) | `01-01_overview.png` | `results/ik_chess/feh/show.sh` | see `ik_chess/README.md` on that branch |
| Scene: springs, chess clock, scenery ([#101](https://github.com/flhkl1/chess-bot/issues/101), PR #102, #106) | branch `ik-chess`: `results/ik_chess/scene/feh/` | committed on that branch | 13 images | `00_overview.png` | `results/ik_chess/scene/feh/show.sh` | see the scene section of `ik_chess/README.md` on that branch |
| Piece-set library ([#89](https://github.com/flhkl1/chess-bot/issues/89), PR #103) | branch `ik-chess`: `results/piece_sets/feh/` | committed on that branch | 7 images | `00_overview.png` | `results/piece_sets/feh/run.sh` | see `docs/PIECE_SETS.md` on that branch |
| pi0.5 retrain for the long arm ([#39](https://github.com/flhkl1/chess-bot/issues/39), PR #40) | branch `pi05-extended`: `results/pi05_extended/feh/` | committed on that branch | 12 images | `01_overview.png` | standard command | see `src/policy/README.md` on that branch | 
| IK chess, real arm ([#28](https://github.com/flhkl1/chess-bot/issues/28), PR #38) | branch `ik-real` | no deck yet | | | | |
| IK chess, FIDE Laws audit ([#81](https://github.com/flhkl1/chess-bot/issues/81), PR #82) | branch `fide-arbiter`; [docs/FIDE_COMPLIANCE.md](FIDE_COMPLIANCE.md) (PASS/FAIL table, verbatim Articles) | no deck | | | | |
| Overhead-fix ViT run (PR #24) | branch `f-run` | adds slide 08 to the overhead deck above | | | | |

Slide counts for decks on main were taken on 2026-11-17 and for branch decks on 2026-11-18, and they drift as decks grow; `ls <deck>/*.png | wc -l` is the truth.
