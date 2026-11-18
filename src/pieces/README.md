# Piece recognition (`src/pieces/`)

Per-square piece recognition from a rectified board photo: board corners (BoardNet + lattice refinement), homography, per-square ViT classifier, plus a legal-move layer on top. Code is split by experiment:
`real/` (ChessReD-trained models, stress tests in `real/stress/`), `multiset/` (YouTube-frame dataset, validated labelling, self-training, evaluation), `overhead/` (Kripner's SO-101 overhead camera, samryan18 photos, F run), `rules/` (legal-move reader and illegal-move flags), `camera/` and `probe/` (other agents).
Back to the [project README](../../README.md); all decks are also listed in [docs/PRESENTATIONS.md](../../docs/PRESENTATIONS.md).

## Results & presentation

Every experiment reports its numbers in [RESULTS.md](../../RESULTS.md) (entries dated 2026-11-15 and 2026-11-16, search for STRESS, MULTISET, OVERHEAD, RULES LAYER, ILLEGAL-MOVE FLAG, PART 3) and as a feh deck (PNG slides + one caption file per slide). All five decks below are **local-only** (gitignored under `results/pieces/real/*/feh/`): they show ChessReD / ChessQ / Fenit photos, YouTube video frames or Kripner's frames, which we keep out of git. Regenerate them on the machine that has the data (`data/pieces/`, `data/kripner_real/`), from the repo root, with the `.venv` python.

Open any deck: `cd <deck folder> && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png` (`c` toggles the caption, `q` quits; or `feh -F --caption-path captions --sort name *.png`).

| Deck | Folder | Slides | Regenerate | Numbers | Issues / PRs |
|---|---|---|---|---|---|
| Stress tests of corners -> homography -> per-square classifier (T1-T6) | `results/pieces/real/stress/feh/` | 19 | `python src/pieces/real/stress/deck_t1.py && python src/pieces/real/stress/deck_t46.py && python src/pieces/real/stress/deck_main.py && python src/pieces/real/stress/deck_ends.py` | RESULTS.md "STRESS TESTS ... T1", "T2 / T3 / T5 RESULTS", "T4 corner jitter and T6", "T4b" | [#16](https://github.com/flhkl1/chess-bot/issues/16), [#9](https://github.com/flhkl1/chess-bot/issues/9), [#17](https://github.com/flhkl1/chess-bot/pull/17) |
| Multiset dataset + ViT (data, labels, BoardNet before/after, per-set results) | `results/pieces/real/multiset/feh/` | 14 | `python src/pieces/multiset/deck_multiset.py && python src/pieces/multiset/deck_multiset2.py && python src/pieces/multiset/deck_multiset3.py` | RESULTS.md "MULTISET PHASE A / B / C / D" | [#9](https://github.com/flhkl1/chess-bot/issues/9), [#17](https://github.com/flhkl1/chess-bot/pull/17) |
| Overhead camera (Kripner real episodes): can we read the move? | `results/pieces/real/overhead/feh/` | 10 (slide 08 = F run, built) | `python src/pieces/overhead/deck.py` | RESULTS.md "OVERHEAD (issue #13) PART 1", "CONFOUND CHECK (3B)", "E2" | [#13](https://github.com/flhkl1/chess-bot/issues/13), [#18](https://github.com/flhkl1/chess-bot/pull/18), [#24](https://github.com/flhkl1/chess-bot/pull/24) |
| F run: elevation-scaled upright crop + samryan18 overhead photos | slide `08-01_F_run.png` of the overhead deck | 1 | `python src/pieces/overhead/f_report.py multiset_vits_uprightel_sam "F (uprightel + samryan18)"` after `bash src/pieces/overhead/run_F_eval.sh <name> dinos-ft-uprightel <ckpt>` | RESULTS.md "PART 3F" | [#13](https://github.com/flhkl1/chess-bot/issues/13), [#24](https://github.com/flhkl1/chess-bot/pull/24) |
| Rules layer: legal-move reader, illegal-move flags | `results/pieces/real/rules/feh/` | 6 | `python src/pieces/rules/deck.py` | RESULTS.md "RULES LAYER", "ILLEGAL-MOVE FLAG v2", "E2" | [#7](https://github.com/flhkl1/chess-bot/issues/7), [#18](https://github.com/flhkl1/chess-bot/pull/18) |

Pipeline order to rebuild a deck's inputs: `src/pieces/multiset/` (`make_rows.py`, `run_shard.sh`, `run_label.sh`, `run_round.sh`, `build_items.py`, `eval_models.sh`), `src/pieces/overhead/` (`extract_frames.py`, `corners.py`, `score.py`, `eval_king.py`, `e2_robot_like.py`), `src/pieces/rules/` (`frame_probs.py`, `run_rules.py`, `flag_v2.py`). GPU jobs go through `dibs`.
