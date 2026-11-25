# YOLO11s on the DINO reader's data, and the 14-board hand-label fine-tune: results (PR #286)

Setup and rules: `docs/yolo_finetune_prereg.md` (written before training; deviation notes are dated there). One seed per model. GT corners, PR #19 rule-box decoder, conf 0.25, class-aware NMS 0.6, imgsz 640. Human-45 hidden squares masked. CIs: paired bootstrap, 1000-2000 resamples; "groups" = resampled by split group.

## Human-45 (held-out 28 boards = evidence; fit 17 = trained on by the fine-tune only)
| model | held-out squares | pieces right | exact | flips | wrong | fit pieces right | fit flips |
|---|---|---|---|---|---|---|---|
| released YOLO11s (before) | 81.3 | 50.3 | 1 | 8 | 329 | 62.0 | 5 |
| A: retrained on DINO's 26,445 boards | 79.7 | 46.5 | 1 | 8 | 358 | 61.7 | 2 |
| B1: A + 14-board fine-tune (pre-registered flags) | 71.2 | 23.3 | 1 | 42 | 508 | 35.8 | 82 |
| B2: A + fine-tune with 1-epoch warmup (the one correction) | 70.6 | 21.8 | 1 | 93 | 518 | 34.3 | 114 |
| DINO 2-means (default reader) | 88.2 | 68.3 | 5 | 4 | 208 | 83.6 | 0 |
| DINO 13-class, before fine-tune | 88.3 | 68.6 | 4 | 7 | 206 | 83.4 | 0 |
| DINO 13-class + same 14-board fine-tune | 89.4 | 71.8 | 3 | 11 | 187 | 99.2 | 0 |

Paired deltas on the 28 held-out boards (squares pp; group CI): A - released -1.64 [-5.09, -0.16]; B2 - A -9.07 [-12.50, -5.04]; DINO 2-means - B2 +17.6 [13.9, 22.3]; DINO 2-means - released +6.86 [2.5, 11.4]; DINO 13-class fine-tune - before +1.08 [-0.47, 1.85] (pieces +3.2 [-1.1, 5.5]).

## Regression sets (pieces right %, [95% CI]; exact boards %)
| set | released | A retrained | B1 | B2 |
|---|---|---|---|---|
| Fenit 299 | 70.2 [67.6,72.8]; 13.0 | 68.2 [65.5,70.8]; 12.7 | 35.0; 0.0 | 28.6; 0.0 |
| ChessQ-30 | 66.9 [57.8,75.2]; 3.3 | 65.8 [53.6,76.0]; 10.0 | 32.2; 0.0 | 31.6; 0.0 |
| ChessReD test 306 | 99.7; 93.8 | 99.6; 92.2 | 49.3; 0.0 | 47.9; 0.0 |
| held-out videos 1906 | 98.5; 68.2 | 98.9; 75.7 | 47.3; 0.0 | 48.2; 0.0 |
| Kripner move reading, source known / no prior | 61.0 / 31.3 | 47.9 / 13.5 | 15.1 / 1.2 | 22.0 / 1.9 |

Paired A - released: Fenit pieces -2.01 [-3.65, -0.35]; ChessQ -1.15 [-7.4, 4.2]; ChessReD -0.08 [-0.32, 0.15]; videos +0.37 [0.26, 0.49] (exact +7.45 [5.3, 9.5]).

## Decision rules (from the pre-registration)
1. Retrain helps: FAILED (held-out pieces right 46.5 vs 50.3, not an improvement; Kripner move reading -13 pp known-source and -18 pp no-prior, past the 5 pp bound; Fenit -2.0 pp past the CI-excludes-zero line though within the 2 pp bound).
2. YOLO matches DINO: FAILED (DINO ahead by +8.6 pp squares, +22 pp pieces on the same 28 boards, group CIs exclude 0).
3. Fine-tune helps: FAILED (collapse, below).

## What the fine-tune did
Both fine-tunes (B1 flags as pre-registered; B2 with a 1-epoch warmup) destroyed colour discrimination everywhere (ChessReD 99.6 -> ~48% pieces right = chance colour; flips 2 -> 114 on its own fit boards). Label colours on the fit boards were checked by overlay and are correct. Diagnostic on the 14 boards: mAP50 base 0.595 / released 0.617, after fine-tune 0.465 / 0.491 with precision 0.68 -> 0.40. The cause is not established (candidates: 88x repetition of one orange/black board dominating 4 short epochs, AdamW on all weights, no replay). This is a failure of this recipe, not evidence that hand labels cannot help YOLO.

## Exploratory single shot (not in the decision rule): backbone frozen
Fine-tune with `freeze=10` (10 backbone layers frozen), otherwise as B2. Result: collapsed the same way: human-45 held-out pieces right 22.7%, squares 70.9% (vs 46.5 / 79.7 for A; group CI of squares delta [-11.4, -5.3]), side flips 63; fit pieces right 32.5%, 92 flips; ChessReD (first 100 test boards) pieces right 99.3% -> 49.3%. So the collapse is not backbone drift; it comes from the head/neck being trained on these 14 boards (329 repeated rows) with this recipe. Cause still unexplained; not investigated further (a new variant needs a new pre-registration).

## Verdict
Fine-tuning YOLO on our hand labels does not help here, and retraining it on the DINO reader's 2x larger real training set does not close its generalisation gap: it fits its own in-domain data (videos exact +7.5 pp) but is no better, slightly worse, on unseen sets (human-45, Fenit) and clearly worse on the robot's Kripner frames. DINO's default reader stays the recommendation. DINO's own 14-board fine-tune is only a small non-significant gain (as already reported).
