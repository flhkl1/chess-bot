# YOLO11s retrained on the DINO reader's data, then fine-tuned on our hand labels: pre-registration

Written BEFORE any training or any scoring of a new model.

## Revision history
- v1 (first commit of this PR): fine-tune the released YOLO11s on 14 human-45 fit boards + 38 Roboflow boards with a replay mix. SUPERSEDED, never built or run.
- v2 (this file): the user's directive (relayed by main, before any results): "retrain the YOLO on the dataset we trained our DINO model. Apples to apples comparison please (in terms of additional data finetuning). For the actual bounding box labels ... generate it from knowing where the squares are and what label I assigned to it." So: (1) retrain YOLO on the DINO reader's exact training set with rule boxes, (2) fine-tune it on the same 14 human boards with the closest equivalent of DINO's `train13_ft_h45` recipe, (3) compare against DINO before and after. The Roboflow variant is dropped from the main comparison (possible separate later experiment).

## Question
Does YOLO11s trained on the same ~26k real boards as the default DINOv2-B reader (instead of 13.5k) generalise to unseen chess sets, and does the same 14-board hand-label fine-tune help it the way (not) it helped DINO?

## Data (identical to DINO's)
- TRAIN: main `dataset/manifests/combined_train.jsonl`, 26,445 boards (yunkerchess 15,924, chessred_full 4,921, chessflow 3,075, chessred2k 1,442, robertramirez 501, samryan18 484, 4 small sets). Per-square labels and 4 corners (a1,h1,h8,a8). Confirmed identical labels to percep-model's `combined_train_abs.jsonl` (only the 1,442 chessred2k rows differ: abs points at 3072 px originals with corners x2, the manifest at 1536 px copies; I use the 1536 copies).
- VAL: `combined_val.jsonl`, 2,965 boards. Used only to monitor.
- Hidden (-1) squares: none in these manifests. The 6 human-45 boards with hidden squares (3 fit, 3 held out) are never trained on, and scored with hidden squares masked (valid = label >= 0), as for DINO.
- **Boxes are RULE boxes**: PR #19's cylinder rule (`ycommon.piece_box`: class-specific cylinder on the square centre projected through the homography, camera from the corners and `f` where the row has it, else the focal estimate), generated from the user's / dataset per-square labels and corners. Not hand-drawn. Dropped boxes (clipped >70% or <2 px) are counted and reported. QA overlay sheets looked at by me before training.
- Not touched: the original `yolo_work/detect` dataset (new dataset in a new directory).

## Training recipe
- A. YOLO-big: from COCO `yolo11s.pt` (as the original), same hyper-parameters as the released run (`runs/detect_s/args.yaml`): 40 epochs, batch 16, imgsz 640, default augmentation, seed 0. NOTE the original's `optimizer=auto` resolved to AdamW lr0 0.000625 (for ~8.5k iterations); with 26k images auto would silently switch to SGD, so I FIX optimizer=AdamW lr0=0.000625 to keep the original's recipe. The only change is the data.
- Model selection = the DINO rule: DINO trained a fixed 3 epochs and kept the last (val monitored, best == last). So YOLO: last epoch (`last.pt`) after the fixed epoch count; `best.pt` (chosen on val by Ultralytics) is NOT used. Compute gate: a one-epoch pilot in dibs; if the full run extrapolates under ~4 h run locally, otherwise ask main for a Colab estimate.
- B. YOLO-big + 14-board fine-tune, mirroring `train13_ft_h45`: init from A's last.pt, full fine-tune (nothing frozen), the 14 fit boards without hidden squares, the SAME 329-row list (rows repeated 10 + 3 x errors of DINO's base on that board; file `h45_fit_finetune.jsonl`, so the repeats come from DINO's errors, identical additional data), 4 epochs, batch 8, learning rate 0.2 x the main run (DINO ft used 0.2 x lr_head and 0.2 x trunk lr): AdamW lr0 = 0.000125, no warmup, default augmentation, last epoch kept. DINO's val for ft was those same 14 boards (monitor only); same here, no held-out selection.
- Single seed (0) for each. Noted limitation.

## Evaluation (same everywhere)
- GT corners, PR #19 decoder, threshold 0.25, class-aware NMS iou 0.6, imgsz 640 (same as percep-model's human-45 run and the published YOLO numbers).
- Sets: human-45 held-out 28 (PRIMARY; 4 "seen" and 24 "unseen" reported too) and the 14+3 fit boards (train-fit, not evidence); Fenit 299; ChessQ-30 (verified corners); Kripner 259 (move reading); held-out videos and ChessReD test (in-domain regression).
- Models compared on the same boards: released YOLO (before); A YOLO-big; B YOLO-big + ft; DINO: default 2-means DINOv2-B (reader_2means), train13_B_full raw argmax and train13_ft_h45 (percep-model's stored per-square predictions).
- Metrics: squares %, pieces right %, exact boards, side flips, per-mode errors (failure_gallery.mode_of), per elevation bin; paired bootstrap 95% CIs (1000 resamples), over boards and over split groups (the group CI is the one that counts for human-45).

## Success rules (fixed now)
1. Retrain helps: A beats the released YOLO on human-45 held-out pieces-right with the group CI excluding 0, and does not lose > 2 pp pieces-right on Fenit, ChessQ-30, ChessReD test or video test, nor > 5 pp on Kripner move reading.
2. YOLO matches DINO: (A or B) - DINO on the same 28 boards, squares %: reported with CI; "matches" only if the CI includes 0 or is positive; otherwise "behind".
3. Fine-tune helps: B - A on the 28 held-out, pieces-right, group CI excludes 0 on the positive side, side flips do not increase, and rule 1's regression bounds still hold for B.
Everything else is descriptive. No threshold, set or recipe is changed after seeing results; any deviation is written here as a dated note.

## Dated deviation notes
- 2026-11-25 04:00 (written BEFORE the corrected run was started or scored). Fine-tune run v1 used the pre-registered flags (AdamW lr0 1.25e-4, 4 epochs, batch 8, `--warmup-epochs 0`). In this Ultralytics version warmup 0 means NO warmup at all, so a freshly initialised AdamW took full-size steps from step 1. Result: the model was damaged even on its own 14 fit boards (fit pieces right 61.7% -> 35.8%, side flips 2 -> 82; first-epoch train cls loss 3.6 against 0.24 at the end of the main run), so v1 is an implementation failure of "mirror a gentle fine-tune", not evidence about hand labels. Correction, decided from the fit-board / training-loss evidence and not tuned on the held-out boards: ONE rerun (v2) with a 1-epoch warmup from zero (`warmup_epochs=1`, `warmup_bias_lr=0`), everything else unchanged. Both v1 and v2 are reported; v2 is the fine-tune result, whatever it shows; no further recipe changes.
- 2026-11-25 06:00 (before running): fine-tune v2 (the corrected pre-registered one) also collapsed the model (human-45 held-out pieces right 21.8%; ChessReD pieces right 99.6% -> 47.9%, i.e. colour discrimination lost everywhere; label colours verified correct on the fit boards by overlay; diagnostic mAP50 on the 14 boards falls from 0.595 (base) to 0.49). The cause is not established. EXPLORATORY, single shot, reported regardless and NOT part of the decision rule: one gentler fine-tune that freezes the 10 backbone layers (Ultralytics `freeze=10`, mirroring DINO's 5x smaller trunk lr) with everything else as v2. Any further variant would need a new pre-registration.
