# Set adaptation from a known start position (cb-9r03): pre-registered design

Written 2026-11-24 BEFORE any scored run. Branch `setadapt`. Owner: set-adaptation agent. Status: DESIGN ONLY, no results yet.

## Question (user, 2026-11-24)
Does showing the reader ONE labelled image of the set in its starting position (so every piece type and colour is known from its square) make it read later positions of the same set better, and which way of using that image is best: template matching, one-shot, few-shot, test-time training (TTT), or an in-context model trained episodically on our robust dataset? "With and without" for every method.

Rule check: the start image is labelled SUPPORT data (set calibration). The query read uses no move legality, no game history and no piece-count prior. Support labels come from the start layout, which is the one thing the user tells the system.

## Base reader (frozen unless a method says otherwise)
`train13_B_full/squares13.pt` (DINOv2-B trunk, 512-d head, 13-class), global calibration `calib_B_full.json` (percep-model, PR #173). Every adaptation method uses its 512-d per-square embedding `net.head(net.features(crops))` and its calibrated 13-way posterior. Board corners: manifest ground truth for every benchmark board (same corners with and without adaptation). The old default 2-means B (`backbones/out/run_dinov2_b_combined/squares.pt`) is listed as an extra baseline row. YOLO is not touched.

## Methods (each reported alone and fused with the base posterior)
0. Baseline: calibrated base reader, argmax per square.
1. Template matching. (a) classical: normalised cross-correlation (cv2.matchTemplate, TM_CCOEFF_NORMED) of each query square crop against every support crop (all start squares of the same set), searched over 3 scales and a +-12% shift; class score = max NCC over support crops of that class. (b) feature variant: same but cosine similarity of DINOv2 patch features (generic DINOv2-B patches of the same crop, not chess-tuned).
2. One-shot: one support crop per (type, colour) = the first one in a fixed square order (a-file side), nearest neighbour by cosine in the 512-d embedding; empty = one support empty square of each colour.
3. Few-shot: all 32 piece crops + 32 empty crops of the start image, each with K=16 real-photo augmentations (photometric + <=3% corner jitter, no synthetic content), class prototypes = means of L2-normalised embeddings, cosine softmax with temperature. Alone, and log-linear fused with the base posterior, fusion weight chosen on TRAINING EPISODES ONLY (see Splits).
4. Test-time training: start from the base head, fine-tune (a) head only, (b) head + last 2 blocks via LoRA, rank 8, for N in {20, 50, 100} steps on the augmented support crops with an L2-SP penalty toward the base weights (lambda picked on training episodes), then read the query. Restore base weights per episode.
5. In-context learning (ICL): a transformer over [support tokens (512-d embedding + label embedding), query tokens (512-d embedding + square-position embedding)], 4 layers, d=256, 8 heads, trained episodically. Episode = one video or game of the TRAINING split: support = the labelled board closest to the start layout (plus random-board supports, so it learns the general "labelled board of this set" use), queries = other boards of that video. Photometric augmentation of the real photos for both. Loss = cross-entropy on 13 classes at query squares. Negative control: support from a different set (the model must get worse, proving it uses the support). An open local VLM baseline only if one fits 8 GB VRAM after the main arms; no external APIs.

## Benchmark (what exists, checked 2026-11-24)
A set needs a labelled start image AND other labelled images of the SAME set, held out from the reader's training.

| tier | source | sets | support | queries | held out from training? |
|---|---|---|---|---|---|
| T1 unseen set + exact start | Fenit | 1 | the 1 exact start-position photo | 298 other boards | yes (test only) |
| T2 unseen sets, near start | Yunker/ChessFlow test videos (combined_test) | 12 videos with a board <= 8 squares from the start (7 Yunker, 5 ChessFlow) | the board closest to the start position of each video | all other boards of the video (about 500) | yes (by video) |
| T2b unseen sets, any support | all 52 Yunker/ChessFlow test videos | 52 | the labelled board closest to the start (distance reported) | the rest (about 1,900) | yes |
| T4 reference board (any position) | Fenit (5 supports: best class coverage + 4 random), ChessQ (collections with >= 2 verified-corner boards: ChessBar, Gab, Ber-Tiny, Susu, Wooden, Oleg; 'Google Photos' mixes different sets and is excluded), LaCrosse (12 human-labelled boards, varied elevation) | 1 + 6 + 1 | ONE labelled board of the set in ANY position (leave-one-out for ChessQ and LaCrosse) | all other boards of the set | yes (never in training) |
| T3 seen-set control | ChessReD test games (20, exact start, 3 phones) | 1 (same printed board and set as training) | the start photo of the game | the rest of the game, other phones | NO: same set is in training; reported only as a reference, no set-generalisation claim |

Not usable: ChessQ (no start image), Kripner (labels are a lone king), human-45 (single web photos, no start image). Honest limits: T1 is ONE set; T2 videos are one fixed camera, so support and query share the camera angle. The only different-angle evidence is Fenit (to be checked per board) plus the user's own pairs (5->6, 7->8, and #1-#4 when re-sent), which are qualitative.

Support conditions are reported SEPARATELY: `exact start` (T1, T2) and `labelled reference board` (T4). A mid-game support may lack classes (no queen, say): the method's posterior for absent classes falls back to the base reader (DELTA = 0.02 of the base posterior restricted to the absent classes) and the per-episode class coverage of the query pieces is reported.

Deviations from the first draft, decided while building: TTT adapts the head only (1536-d trunk feature -> 512 -> 13) on cached trunk features, no LoRA on trunk blocks (a possible follow-up); the ICL model has NO square-position embedding (permutation-equivariant), because a square index would be a layout prior; the generic-DINOv2 feature variant of template matching uses the not-chess-tuned DINOv2-B mean patch feature.

## Splits and tuning (never on test)
- ICL training episodes and all few-shot / TTT hyperparameters: combined_train videos (episodes) and combined_val videos (fusion weight, TTT lambda and steps, ICL checkpoint, temperature). The trunk was trained on combined_train, so base posteriors there are over-confident; therefore the fusion weight and all calibration-like choices are fitted on combined_val (never gradient-trained, 13 ChessFlow + other val videos), not on train.
- Fenit, ChessQ, test videos, human-45, and the user's images are never used for any choice.
- Support-board choice uses only the support's own labels.

## Metrics (per method, per tier, same boards and corners as the baseline)
Squares %, pieces right % (occupied squares with the right type AND colour), exact boards %, side flips (boards where colour is swapped), per-mode type errors (percep-model's failure modes, `failure_gallery.py` taxonomy), ECE of the final posterior. Paired bootstrap 95% CI of each method minus baseline, resampling boards (T1) and videos (T2, cluster bootstrap). Cost columns: seconds per board, setup effort (one image + 64 labels; one tap for orientation and colour), GPU memory.

## Qualitative
User pairs 5->6 and 7->8: ground truth drafted by inspection, overlay sent to main for the user's confirmation. NOT scored until confirmed. One full-board feh deck per query image with baseline and each method side by side, squares coloured right / wrong / colour-flipped. Looked at by the author before reporting.

## Compute
Local dibs only (peak VRAM about 1-1.5 GB per job, sized from a measured first job + 25%). Colab only after main takes an estimate to the user.

## Risks stated up front
1. T1 is one set; do not generalise from it. 2. Same-camera T2 flatters template matching and nearest neighbour. 3. ICL trained on features of boards the trunk already saw can learn to ignore the support; the wrong-set control checks this. 4. Support labels of the user's marketing photos are drafted by me and may contain errors until confirmed.

---

# Addendum 2026-11-28: chesscog-style fine-tune arm (cb-nza0), pre-registered BEFORE any scored run

Written and pushed before any scored run of this arm. Branch `setadapt-pairs`, PR #346. Owner: set-adapt agent.

## What and why
Wolflein & Arandjelovic 2021 (J. Imaging 7, 94, arXiv 2104.14963; MIT code github.com/georg-wolflein/chesscog) fine-tune their piece classifier on the TWO start-position photos of an unseen set and report 0.17% square error and 89% exact boards on 27 photos of that set. Their base was synthetic-only. Ours is a real-photo reader (`train13_B_full`), and the #290 methods only used frozen features, so this recipe is untested for us; I expect a smaller gain than theirs and will report whatever comes out. Not copied from chesscog: the synthetic base and the illegal-position check (user decision A: the reader stays prior-free; support photos are calibration data, not a prior). Piece colour stays relative: the reader's 13-class head and the colour-agnostic board-level colour step are untouched.

## Arm
- Support: the set's start-position photo(s) with their 64 labels. Real user pairs have two (one from each side). The existing benchmarks have ONE support photo per set (Fenit: the exact start; test videos: the board closest to the start), so the benchmark runs use 1 support photo, not 2. This is a deviation from chesscog and is stated in every table.
- Model: the base reader (DINOv2-B trunk + 512-d head + 13-way classifier). Per set, restart from the base weights; the weights are never carried between sets.
- Training, FIXED iterations, no validation, no checkpoint picking, no tuning of anything on any eval set: 100 iterations, 2 augmented views of the support board per iteration (64 square crops each, cross-entropy on all 64 labels of every view, label smoothing 0).
  - Stage 1, iterations 1-40: head (512-d layer and classifier) at lr 1e-3, trunk frozen.
  - Stage 2, iterations 41-100: head and the WHOLE trunk at lr 1e-4 (lr/10), AdamW, weight decay 1e-4, constant lr after a 5-iteration linear warm-up at the start of each stage. Full fine-tune, not LoRA (LoRA is NOT run).
- Augmentation of the REAL support photo only (no synthetic content): shear of the board quad (x-shear uniform +-0.08 of the board height), scale uniform +-6%, translate uniform +-0.15 square in x and y, 0.012-square corner jitter, plus `data.photometric(strength 0.6)` colour jitter. Because the reader cuts the 64 squares from a fixed grid on the warped canvas, moving the quad corners moves/shears the pieces inside the grid, which is the intended effect.
- Ablation: shear off (shear 0, everything else identical).

## Controls (same queries, same metric, same boards)
1. Base reader (the unadapted `squares13.pt`, calibrated posterior as in #290).
2. Wrong-set support: the model fine-tuned on the NEXT other set's support, applied to this set's queries.
3. Colour-swapped support: fine-tuned with white and black labels swapped in the support (relative colour is the thing a real support can teach). Scored against the TRUE labels (expected: much worse, proving the fit uses the support colour) and against swapped truth (diagnostic only).
4. Shear-off ablation.

## Benchmarks (existing ones first, unchanged corners = manifest ground truth)
- T1 Fenit (1 set, exact start support): queries = a fixed random subset of 100 of the 298 other boards (seed 0), to bound the compute of 3 fits + 4 reads per set.
- T2 near-start videos: the 12 videos with support within 8 squares of the start (as in report.md), queries = a fixed random subset of up to 40 other boards per video (seed 0).
- NOT run in this arm: the T4 reference-board sets (support is not a start position), the 51-video "all" tier.
- User pairs (later, after all labels are confirmed): set A start 1b with its queries, set D start 3 with its queries, cross-set control. Real two-photo supports where two exist.

## Readouts
- Method posteriors: (a) FT alone = argmax of the calibrated 13-way posterior of the fine-tuned model (the base calibration (T, class bias) is reused; ECE is therefore not claimed for this arm). (b) FT fused with base: log p_ft + log p_base, weight 1, no tuning. (c) FT fused with the #290 few-shot prototype posterior (tau and weight 1 fixed, tau from the existing params.json "few alone"): log p_ft + log p_few, no tuning.
- Metrics, each with a 95% paired bootstrap CI of (method - base), clustering by set (T2, 12 sets) or by board (T1): per-square error %, pieces right % (type and colour right on occupied squares), exact-board rate %. Also the colour-only and type-only error counts and side flips.
- Seeds: one fit seed per (set, variant) = 0. Seed variance is NOT measured (stated as a limit).

## Claims allowed
Only numbers measured on these held-out benchmark sets, with the CI. No accuracy figure for the user's sets until they are scored. Failure gallery: worst squares and worst boards per method, true vs predicted.

## Amendment 2026-11-28 (before any scored run): missing images
One Fenit query image (`images/fenit/8_8_1p1k4_5ppp_PPK1p3_6P1_5PP1_8_b.jpg`) no longer exists anywhere on disk (the old percep-yolo dataset folder is gone; the other 323 missing paths were found under chess-bot-pieces/data/pieces/stress). The pre-registration did not cover missing items. Rule applied: a query image that cannot be read is removed from the candidate list BEFORE the seeded random subset is drawn, so T1 draws 100 of the 297 readable boards. No other item is dropped. Software: timm 1.0.31 (pip-installed into the scratch dir because the shared venv's timm symlinks are broken), recorded in the results.

## Result of run v1 and pre-registration of v2 (2026-11-29)
v1 (the recipe above, scored on the benchmark): the fine-tuned reader is far WORSE than the base reader (T2 near-start videos: squares error 36.0% vs 0.60%; Fenit 14.5% vs 4.9%; numbers and CIs in `results/pieces/setadapt/chesscog_arm.md`). Before calling it a result I ran a support-only sanity check (`arm_sanity.py`, no eval boards): the fine-tuned model reads its OWN support photo at 0.70 / 0.67 accuracy when clean but 0.97 / 0.96 under the training augmentation, while the base reader reads it clean at 0.97 / 1.00 and augmented at only 0.67 / 0.54. So v1 trained only on augmented views and the model drifted to the augmented-view domain, losing the clean domain that queries live in (no BatchNorm exists in this reader, so BN statistics are not the cause; the corner order matches extract.py). v1 is kept and reported as measured; it is NOT replaced.
v2, post-hoc and labelled so (the change is motivated by the support-only diagnostic, not by eval numbers): ONE change, `--clean_p 0.5`: each training view is the clean un-augmented support view with probability 0.5, otherwise augmented exactly as in v1. Everything else (schedule, lrs, controls, benchmark, subsets, metrics, fusion) is identical. It is reported as "v2 (post-hoc)" next to v1, and v2 is a single try, no further tuning on the benchmark.

## Result of v2 (post-hoc, 2026-11-29)
v2 (half clean training views) is still far worse than the base reader: T2 near-start videos squares error 17.7% vs 0.60% (pieces right 64.4% vs 98.4%), Fenit 19.2% vs 4.9%. Fused with the #290 few-shot posterior it is neutral on T2 (+0.10 pieces right, CI -0.29..+0.57) and slightly negative on Fenit (-1.44 [-2.91, -0.07]). Controls behave as a support-reading model should (colour-swapped support: T2 pieces right 1.8%; wrong-set support: 39.9%), but no variant beats the base reader. The cause of the poor transfer is NOT traced: my hypothesis (not a finding) is that full-trunk fine-tuning on the 64 crops of one board overfits that board. Not run: LoRA / lower trunk lr / two-photo supports / frozen trunk, because the pre-registration allowed one recipe plus one post-hoc fix and no tuning on the benchmark.
