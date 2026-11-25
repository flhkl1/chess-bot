# Data card: real labelled board photos (work in progress, percep-data branch)

## Diversity metric (fixed 2026-11-22, so the 10x target cannot drift)
Rows are NOT the unit: video frames of one game are near-duplicates. The unit is the **look cluster** = one physical set + board + light/camera look.
Estimated by `src/pieces/percep_data/{pick_per_group,embed_groups,cluster_sets}.py`: one frame per (split, source, group), DINOv2-small CLS,
centred, average linkage, cosine distance < 0.65. Checked by eye on a cluster sheet (many wood-board Staunton clusters are still near-duplicates, so 71 is an upper-ish count).
Also reported: lighting bins (luminance/colour-cast of that frame: dim L<85, bright, warm/coloured, normal) and angle bins (`elev` or a foreshortening proxy from the corner quad).
**10x target = 10x look clusters AND 10x rows of non-normal light, measured the same way, plus a held-out unseen-set bad-light test.**

## Baseline (combined_{train,val,test}, 2026-11-22), see `dataset/baseline_inventory_20261122.json`
| | rows | groups (videos/games) | look clusters |
|---|---|---|---|
| train | 26,445 | 629 | 67 |
| val | 7,703 (4,738 are Yunker val whose images are NOT on Drive) | 84 | 9 |
| test | 4,071 | 74 | 26 |
| all | 38,219 | 787 | 71 |

Lighting (rows): train normal 25,151 / warm 1,245 / dim 49. Test normal 3,363 / warm 643 / bright 42 / dim 23. Essentially no dim, backlit, single-lamp data.
ChessReD: 100 games = 1 look cluster. Angle (proxy): almost nothing at >= 60 deg or close-up.

## Change 2026-11-22: imageless rows dropped from combined_val
The 4,738 `images/yunker_val/*` rows had no image anywhere (not on Drive, not locally). They were removed from `combined_val.jsonl` (now 2,965 rows, 9 look clusters).
The removed rows are kept in `dataset/manifests/combined_val_yunker_val_imageless.jsonl` in case the videos are re-fetched.

## Eye-check rule and the novelty bucket (2026-11-23)
Before any board is served in label_ui a person looks at its grid sheet (`queue_sheet.py`) and drops it if any of these holds (also in `build_queue.py`'s docstring):
- not a chess board (xiangqi, draughts, tiles, floor) or the grid is not on the squares (`board_check.py` alternation SNR < 1.0 flags the obvious ones);
- a **figurative, themed or novelty set** (animals, carved figures, character sets, abstract block sets): routed to the **held_out_novelty** bucket, never training;
- a museum or display-case photo through glass, or a frame with several boards;
- too few pieces, or the board mostly hidden.
`dataset/manifests/novelty_heldout.jsonl` (9 CC photos, `split=held_out_novelty`, licences per row; images on Drive `images/cc_photos/`) is the out-of-distribution check for calibration: the reader should say "not sure" on these, not misread confidently. `dataset/novelty_boards.txt` lists them for the tools: `build_queue.py` never queues them for training and `fold_answers.py` writes any answer on them to `<out>.novelty.jsonl`, never to the training rows.
**CC source hit rate:** of 7,421 downloaded Commons/Openverse images, 117 pass the board gate, 36 were real boards with pieces, and 9 of those 36 (25%) are figurative, display-case or multi-board (plus 1 more with a bad grid), leaving about 26 standard-set boards in 7,421 (0.35%). The next CC batch must be screened for museum and novelty content before the grid sheet.

## Status at the end of the online phase (2026-11-23)
**Human-labelled new real boards: 45** (all 64 squares confirmed per square by the user, `label_source: human`; accept_all was never used):
| source | licence | boards | pieces | queens / kings / bishops | file |
|---|---|---|---|---|---|
| LeRobot SO-100/101 home recordings (Hugging Face; 13 boards from 9 authors) | apache-2.0 | 13 | 220 | 19 / 15 / 23 | `manifests/lerobot_hf_human_labelled.jsonl` |
| Wikimedia Commons / Openverse CC photos (20 boards, 20 authors) | CC BY-SA 2.5/3.0/4.0, CC BY 2.0/3.0, CC0, BY-NC 2.0 (per row) | 20 | 543 | 35 / 38 / 62 | `manifests/cc_photos_human_labelled.jsonl` |
| Kaggle nathanlacrosse/chess-vision-dataset, TRAIN split only (12 boards) | CC0 | 12 | 290 | 22 / 21 / 40 | `manifests/lacrosse_chessvision_human_labelled.jsonl` |
| total | | 45 | 1,053 | 76 / 74 / 125 | |
41 squares are `-1` (hidden by the arm, or can't-tell after four looks) and are ignored by any loss. Every reviewed square carries a `label_history` (stages review1, triple, quad; new answer wins). Net label uncertainty after four looks: 10 of 2,841 labels (0.35%) differ from the first labels; 227 of 243 reviewed squares confirmed the first label. Rows with a colour convention (`colour_convention`): the Mephisto toy board (red = black side) and the orange/black designer set (orange = white side).
**Use rules.** All of these are web/online sources: never a gate or held-out board (`split: unassigned`; the gate is the rig, see `docs/CAPTURE_PLAN_REAL_RIG.md`). Held out for good: the LaCrosse TEST split (40 photos, `split=held_out_test`), the CC BY-NC-ND images (eval only, `use=eval_only_no_derivatives`), and the 9-photo novelty bucket (`manifests/novelty_heldout.jsonl`, `held_out_novelty`). A label `x`/can't-tell is `-1`. Labels never encode legality; illegal positions are fine.
**Looks.** The online pool added about 22 labelled looks to the 71 baseline clusters (the measure defined at the top of this card), far from 10x. Unlabelled but on Drive: 2,343 LeRobot frames (`manifests/lerobot_hf_frames.jsonl`, licensed rows only; 98 unknown-licence frames are not listed), 36 curated CC photos (`manifests/cc_photos_candidates.jsonl`), 179 LaCrosse photos with author corner points (`manifests/lacrosse_chessvision_unlabelled.jsonl`), 100 synchronised frames of the nov21 rig (`manifests/nov21_act_frames_unlabelled.jsonl`). Not usable: Roboflow Universe (single-piece collections, synthetic composites, README-corrupted classes; `dataset/roboflow_kaggle_survey_20261123.json`) and the YouTube probe (97 videos, about 7 with a physical board; `dataset/yt_probe_results_20261122.jsonl`; the FIDE final gave 1 accepted frame of 1,492).
**Prefill error of the DINOv2-L reader on these 45 boards** (first guess vs final labels): all squares 8.2% wrong; pieces 21.7% wrong; worst classes Q 44%, q 40%, b 38%, B 36%, r 28%, R 25%. Details on PR #174 and issue #59.
**Tools** (`tools/label_ui/`, `src/pieces/percep_data/`): per-queue token on image URLs and answers (stale-crop bug fixed, test first), Shift+A accept-all-for-board and Shift+G whole-board-bad, a review display ("you: X / model: Y"), an All-done screen with `/api/summary`, `serve_queue.sh`, `wait_complete.sh`, builders (`build_queue`, `build_review`, `build_triple`, `build_quad`, `build_review2`), folds (`fold_answers`, `fold_review`, `fold_triple`, `fold_quad`, `fold_review2`), `label_timing.py`, `board_check.py` (alternation SNR), `queue_sheet.py` (eye-check sheets). Tests: `python tools/label_ui/test_stale_cache.py`.

## queue_review2 cancelled (2026-11-24)
The user cancelled the review step in the annotator on 2026-11-24 ("forget the review in my annotation tool"). `queue_review2` (75 squares where percep-model's new reader had calibrated probability > 0.99 and disagreed with the final labels, over 22 boards) was taken off the server with 0 answers and was NOT folded. Those 75 squares keep the user's existing final labels (after review1, triple and quad); they were not re-reviewed against the new reader. The ids list is kept in `data/harvest/queue_review2/ids_confident_disagreements_p099.jsonl` (archived on Drive under `archive/harvest_20261124/harvest/queue_review2/`). `fold_review2.py` and `build_review2.py` stay in the tree but nothing is applied. The 8 screened Commons boards (`manifests/cc_photos2_candidates.jsonl`, `candidate` rows) remain an optional labelling batch and are not served unless asked.

## Targeted collection for the reader's type failures (2026-11-24, PR #269)
Aim: real boards for percep-model's top piece-type modes (other_type, pawn_to_bishop, qkb_mixup), counted in new distinct sets. Procedures, checks, tags and the split rule: `docs/TARGETED_DATA_PROCEDURES.md`.
| source | result | manifest | label_source |
|---|---|---|---|
| Roboflow `block/chess-pieces-wrdbb` (CC BY 4.0): new set, black/white vinyl board on a grey desk, cream and brown wooden pieces | 30 of 628 photos auto-accepted (681 pieces: pawns 295, queens 50, kings 42, bishops 105); 52 queued, not labelled | `manifests/roboflow_boxes_accepted_block.jsonl` | `roboflow_boxes` |
| Roboflow `politechnika-warszawska/chess-bprbi` (CC BY 4.0): new set, light wooden folding board | 8 of 141 deduped photos accepted (121 pieces); 17 queued | `manifests/roboflow_boxes_accepted_polit.jsonl` | `roboflow_boxes` |
| Wikimedia Commons category crawl (2,066 new CC / public-domain candidates, 973 authors) | first 429 screened: 18 pass the board gate and alternation check; 8 kept by eye as an optional label_ui batch, 3 to the novelty bucket | `manifests/cc_photos2_candidates.jsonl` (images on Drive `images/cc_photos2/`) | none yet |
Not usable / blocked: Roboflow export access hit the weekly limit for workspaces under 30 days old (HTTP 429, about 6 days), so about 20 further overhead multi-piece projects cannot be pulled before about Nov 30; Roboflow projects rejected after looking at actual images (digital icons, single-piece boards, synthetic composites, README-corrupted class names); 7 newer LeRobot datasets (single pieces, one simulation).
Angle bins (camera elevation from the corners): the human-labelled boards have only 2 at >= 75 deg; near-overhead is the thin bin and online sources do not supply it (the rig's overhead camera does). `roboflow_boxes` labels are machine-checked author boxes, never human-confirmed: they are excluded from tuning and from held-out numbers.

## Near-overhead outcome and lesson (2026-11-24, online search wound down)
Lesson: online sources give about 0 near-overhead real boards; the reader should warn on too steep views (user decision: no overhead captures, `docs/OVERHEAD_CAPTURE.md` is NOT PLANNED).
- Camera elevation of online boards, bins <45 / 45-60 / 60-75 / >=75 deg. Human-labelled (45 boards): 10 / 14 / 19 / 2. Unlabelled Commons candidates (13): 2 / 5 / 6 / 0. Novelty held-out (10, one added from the third Commons snapshot): 5 / 5 / 0 / 0. Roboflow machine-checked boxes (38 boards, 2 sets): 30-60 deg.
- Video probe (40 videos, 3 x 120 s windows each, one frame per 20 s, faces dropped): 687 frames, 136 boards found. In the first 12 videos the only physical boards were 7 distinct frames of one set at 49-55 deg (eye-checked). In the other 28 videos 25 distinct frames passed the gates; only the two at >= 75 deg were eye-checked, and both are screen captures of a digital wood-theme board, so `is_physical` (`physical_check.py`) has a known miss: a textured wood-grain digital board passes it. Not eye-checked: the other 23. Best near-overhead physical video frame: 74 deg with a hand in view (WIRED), not usable.
- Roboflow: weekly foreign-export quota is exhausted until about Nov 30; no forks. The turnkey queue (ranked, class maps, dropped list with reasons) is `dataset/roboflow_pull_queue_20261124.json`; `rf_loader.py` reads the 12 abbreviation codes (BB..WR) only as a complete set.
