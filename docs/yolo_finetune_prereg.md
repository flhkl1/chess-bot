# YOLO11s fine-tune on our hand labels: pre-registration (written BEFORE any training)

Question (user): "What if we fine-tune YOLO with our manually annotated data too?"

## Recipe (fixed; one run, one seed, no selection)
- Start: release `yolo11s-pieces-v1` (`yolo11s_detect_pieces.pt`, sha256 8c1bb29b...). Detect model only; the pose model is untouched (all scoring uses ground-truth corners, so it isolates the piece model, same as the percep-model's human-45 baseline, PR #284).
- Ultralytics: optimizer SGD, lr0=0.001, lrf=0.1, momentum 0.937, warmup_epochs=1, close_mosaic=3, 12 epochs, batch 16, imgsz 640, original augmentation (fliplr 0.5, mosaic 1.0, hsv, scale 0.5, translate 0.1, erasing 0.4), seed 0, val=False.
- The submitted model is `last.pt` after epoch 12. `best.pt` is NOT used: it is chosen on the yaml val split, which is a selection step. The pilot measures time/VRAM/RAM only; no pilot checkpoint is scored on the held-out boards.
- Replay (anti-forgetting): 4000 images drawn with a fixed seed (0) from the ORIGINAL training mix (video train + ChessReD train; 13,551 images), original rule-box labels.

## Training data (new)
- human-45 FIT half only: 17 boards in `human45_split_ids.json`, of which 14 are trainable (3 have hidden squares (-1); an unlabelled piece would train as background, so those 3 are eval-only).
- 38 Roboflow boards (`roboflow_boxes_accepted_{block,polit}.jsonl`, CC BY 4.0, PR #269). Their per-square labels were derived from Roboflow's hand-drawn boxes; for training I RE-DERIVE their boxes from square labels + corners with PR #19's rule, so every training box follows one convention (the decoder inverts that rule).
- **All human boxes are RULE boxes (cylinder rule in `ycommon.piece_box`), not hand-drawn.** Square labels and corners are hand-made; box extents are not.
- The 52 new images are repeated 20x as distinctly named symlinks (1040 entries, ~20% of each epoch) so 52 images are not drowned by 4000.
- Held-out half of human-45 and anything from a held-out group is never trained on; nothing here is tuned on it.

## Evaluation (same decoder, threshold 0.25 as the published numbers, class-aware NMS iou 0.6, imgsz 640, GT corners)
- human-45 held-out 28 (PRIMARY), fit 14+3 reported separately (train-fit, not evidence).
- Regression sets: Fenit 299, ChessQ-30 (verified corners), Kripner 259 move reading, ChessReD test, held-out videos (in-domain).
- Metrics: squares %, pieces right %, exact boards, side flips, per-mode type errors, per elevation bin; paired bootstrap 95% CIs (1000 resamples) over boards; for human-45 also resampling by split GROUP (the 28 boards cluster by group), and the group CI is the one that counts.
- "Before" = the released weights scored by the same code (human-45 numbers from percep-model: held-out squares 81.3%, pieces right 50.3%, exact 1/28, flips 8).

## Decision rule (numbers fixed now)
ADOPT only if ALL hold:
1. human-45 held-out pieces-right delta (after - before), group-bootstrap 95% CI excludes 0 on the positive side, and squares % delta is not negative;
2. on each of Fenit, ChessQ-30, ChessReD test, held-out videos: pieces-right point-estimate drop <= 2 pp and exact-board drop <= 3 pp; Kripner move-reading drop <= 5 pp;
3. side flips on human-45 held-out do not increase.
Otherwise: not adopted. Exploratory ablations (human-only, Roboflow-only) are reported but are never used to choose the final model.

## Not claimed
One seed, 28 held-out boards from few groups: a pass is evidence, not proof. The held-out boards include looks (CC photos, LeRobot) the percep-model had already seen (reported separately).
