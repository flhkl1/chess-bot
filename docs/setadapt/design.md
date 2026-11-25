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
