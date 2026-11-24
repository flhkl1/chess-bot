# reader2: calibrated walk-up board reader (PR #173, issue #9)

**Status (2026-11-24): measured, NOT a solution to the 99% goal.** The reader reads real boards without a legality or game-state prior, but on real photos about 10% of
occupied-square reads are wrong (piece type), so no board is certifiable at 99%. Nothing here is wired into the robot runner. Real data only (no synthetic images);
photometric augmentation of real photos is allowed (user, 2026-11-22). Colab units used: 0.

## What is in here, and what is ON
| piece | file | default |
|---|---|---|
| interface spec (`read_view`, `read_views`, prior-corrected fusion `fuse`, surface argument, wrist pose mode, capture format) | `read_view.py`, `capture_format.py` | spec + `fuse` implemented and tested; `read_view`/`read_views` are NOT wired to a model |
| direct 13-class per-square reader (empty + PNBRQK + pnbrqk), resumable training | `train13.py`, `eval13.py` | the 2-means head stays the default in the runner; the 13-class head did not win (below) |
| calibration (temperature + per-class bias, group split, gate row with Clopper-Pearson) | `calibrate.py` | ON when a checkpoint is used |
| orientation term | `orientation.py`, `fit_orientation.py` | **geometry (square-colour pattern) ON; rank-layout cue OFF** (opt-in `use_layout=True`, it is a positional prior) |
| colour: board-level relative colour v1 / v1c, learned v2 (set transformer, per-side recolour augmentation) | `colour_v1.py`, `colour_v2.py` | **OFF**: no variant replaces the network's colour (below) |
| failure gallery (per-mode slides, review queue), run after every evaluation | `failure_gallery.py` | ON for evaluation rounds |
| shared-error floor between camera views, paired-capture format | `shared_error.py`, `capture_format.py` | needs real paired captures (none exist yet) |
Weights are not in git: Drive `Pathfinder:chess_data/percep_model/20261124/` (`train13_B_full/squares13.pt`, `colour_v2_snapshot.pt`, `calib_B_full.json`, `orientation_fit.json`).

## Measured results (all on real photos; numbers in `results/pieces/reader2/*.json`)
- **Baseline** (old DINOv2-L + BoardNet, 938 unseen frames): exact boards Fenit 54.5%, ChessQ-30 43.3%, Yunker 82.1%, ChessFlow 71.7%, Kripner 47.1%, rig overhead (one piece) 91.7%. The product of per-square top probabilities never reached 0.99 (max 0.983).
- **Head test, 13-class vs 2-means** (both DINOv2-B, same 26,445 boards, same recipe, one seed, paired by board): Fenit (299) 39.1% vs 47.5% (-8.4 pts, CI -12.7..-3.7); ChessQ-30 +6.7 (CI -6.7..+20); Yunker (329) +0.3; ChessFlow (152) +2.6; Kripner (104) +10.6 (CI +3.8..+17.3, arm region); human-45 no difference. **Decision: keep 2-means as the default.**
- **Human-labelled 45 boards** (final labels, 2,839 squares): 13-class 8/45 exact, 89.9% per square, 5 side flips, 251 type errors; old 2-means B 9/45, 90.2%. Held-out half (28 boards): 4/28 vs 5/28. **Colour is not the problem on real photos; piece type is** (other type 131, pawn-to-bishop 60, queen/king/bishop 52, piece-read-empty 28, black rook/bishop/queen-to-king 8, side flip 5, empty-read-piece 4). 75 squares are wrong at calibrated p > 0.99 on 22 boards (sent to percep-data for review).
- **Calibration:** in distribution the product board confidence is roughly calibrated (0.959 -> 0.961 exact); on unseen sets it is not (Fenit+ChessQ: 0.94 -> 0.72). Per-square: 24 of 382 squares at p > 0.99 were wrong on 7 hand-labelled boards (needs ~1e-4). The 99% claim cannot be made.
- **Fenit side flips**: the same 66 boards (22%) are flipped by both heads (one set with orange 'white' pieces). 2-means fails because its learned embeddings never saw such a set (cluster purity 0.58 vs 1.00).
- **Colour** (exact boards / side flips, today's reader -> method): v1c Fenit 41.8 -> 42.8% (387 -> 166 flips) but Yunker 77.2 -> 72.9% (27 -> 77) and ChessFlow 70.4 -> 63.8% (1 -> 53). v2 replacing colour: Fenit flips 387 -> 61 but Yunker 77.2 -> 54.7%, rig 91.7 -> 0% (a lone piece has no relative evidence). v2 behind a gate (network colour kept unless it disagrees with the model on 10-90% of pieces, swapped at >= 90%, only for boards with >= 4 pieces): Fenit 41.8 -> 43.1% (387 -> 48 flips), Yunker 77.2 -> 76.6% (27 -> 35), ChessFlow 70.4 -> 69.1% (1 -> 20); human-45 held-out unseen unchanged (flips 4 -> 4). **Caveat: the >= 4-piece rule was added after the replace run exposed the lone-piece failure, so the gated numbers are optimistic on those boards, and the Fenit gain is on boards seen during design.** Verdict: promising, unproven, OFF.
- **Orientation:** fitted on a group-split fit half, measured on 501 held-out boards where rotating the board changes the read.
  - Geometry only (default): the square-colour pattern separates {0, 180} from {90, 270}; the 0/180 tie is reported as ~0.5/0.5, no rotation reaches oriented confidence 0.9 (0 of 501; also 0 on the few-piece, endgame and advanced-pawn strata). Haarlem 1946: two rotations 180 degrees apart share the mass.
  - With the rank-layout cue (opt-in): orientation accuracy 94.6% overall; on the strata that can fool it, 80.4% (<= 6 pieces, n=102), 85.3% (<= 12 pieces, n=170), 70.4% (advanced pawns, n=27); still 0 wrong-rotation reads at oriented confidence >= 0.9 (0 of 174 endgame-or-advanced boards, 95% upper bound about 2%), but it reaches 0.9 on only 14 of them. Haarlem 1946: confident in exactly one rotation (0.941).
- **Novelty boards** (9 unlabelled figurative/museum photos): 8 of 9 have board confidence <= 0.12 (not certifiable); the Haarlem board is the exception (a real standard board).

- **Fine-tune on the human-45 fit half (NOT merged):** 14 boards (about 900 squares), rows repeated by error count, small learning rates; held-out half (28 boards, 1,764 squares) errors 206 -> 187 (11.7% -> 10.6%), paired-bootstrap 95% CI of the reduction over boards [0, 39] (touches 0), exact boards 4 -> 3, boards improved 12 / worse 8 / same 8. Per mode: pawn_to_bishop 45 -> 25 (14.0% -> 7.8% of pawns), other_type 99 -> 98, qkb_mixup 40 -> 43, side_flip 7 -> 11, dark_to_king 7 -> 3, piece_read_empty 8 -> 5, empty_read_piece 0 -> 2. Fit-half errors 70 -> 8 (memorised). Weights kept on Drive (`train13_ft_h45/squares13.pt`) for the record only.

- **View-aware calibration (elevation from the corners; `elevation_calib.py`):** held-out qkb_mixup and other_type errors concentrate in steep views. Other-type errors: 88 of 105 are at >= 60 degrees (24% of occupied squares at 60-75 degrees, 50% at >= 75 degrees with only 2 boards; 5% below 60). Queen/king/bishop: 30% at 60-75 and >= 75, 24% below 45 (n=29 squares), 11% at 45-60. A temperature per elevation bin fitted on the 17 fit boards only (T = 1.66, 1.39, 1.91 for 0-45, 45-60, 60-75; no fit board at >= 75, so global T there), evaluated on the 28 held-out boards: ECE 0.092 -> 0.051; wrong squares at p >= 0.97: 85 -> 25 (at 60-75 degrees: 61 -> 4, ECE 0.141 -> 0.071); wrong at p >= 0.9: 116 -> 59; squares at p >= 0.9: 1606 -> 1475. The >= 75 degree bin is untouched (15 wrong at p >= 0.97, 2 boards): near-overhead views remain the unfixed ambiguous case and are a distinct condition in the data plan. Small fit half: treat the temperatures as a first estimate. Not wired into `calibrate.py` yet.

## Limits and open problems
- Type errors on real photos (about 10% of squares on the human-45) block the goal; the data plan is `results/pieces/reader2/data_plan_type_modes.md`.
- Held-out sets are small (45 human boards, 7 CC boards, Fenit 299, ChessQ 30). Differences of one or two boards are not evidence; every table above states the board count.
- Corners come from the dataset's ground truth in most numbers; BoardNet corners lose 5-15 points on Fenit and fail on Kripner's fisheye frames.
- No real warped-board capture and no real wrist or paired fixed/wrist captures exist, so the surface argument, the wrist channel and the shared-error floor `f` are unmeasured.
- The 99% goal stays open (`needs-user` for rig captures).

## Reproduce
`train13.py` (resumable, `--init`/`--repeat` for tiny fine-tunes), `eval13.py`, `calibrate.py`, `failure_gallery.py --set NAME=EVAL_BASE:ITEMS_JSON[:src,...] --calib calib.json --out DIR`, `fit_orientation.py` (after `orient_dump.py`), `colour_v2.py extract|train|eval`, `eval_colour.py`, `eval_v2.py`, `compare_heads.py`. Training and evaluation jobs go through dibs.
