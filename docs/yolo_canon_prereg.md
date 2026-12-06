# PiecePose on a canonical board crop: pre-registration

Written 2026-12-03, BEFORE the model of this experiment was trained or scored. Branch `yolo-canon-crop`, code in `src/pieces/yolo/canon/`.
The success rules below were written first. Three short pilot runs then chose one loss setting (see "Pilots"); the rules were not changed after them.

## Why
The released detector (`yolo11s-pieces-v1`, PR #19) reads its own domain very well and unseen sets poorly. Two readings of the stored numbers motivate this experiment.

1. **Most of its deficit against the DINO reader on the human-45 held-out boards is missed pieces, not wrong types.** `results/pieces/reader2/yolo_human45_report.json`: YOLO has 329 wrong squares, 130 of them "piece read as empty" (DINO 2-means: 7 of 208). Type errors are level (pawn-to-bishop + Q/K/B + dark-to-king + other: 188 for YOLO, 197 for DINO). 115 of the 130 misses sit in the 60-75 degree bin (13 boards).
2. **Scale at the model input differs by source.** With the whole photo at imgsz 640, one square is about 57 px on the YouTube crops and ChessReD (85% of the training boards), 54 px on Fenit and ChessQ, 34 px on samryan18, 21 px on Kripner's robot camera and about 28 px on the nov21 rig frames (measured from the manifests' corners). `docs/NOV21.md` reports the same thing from the rig: wrong classes on the full frame, right on a crop around the board.

Hypothesis: a detector that always sees the board at one scale, and that says where each piece stands with a point instead of a box, loses fewer pieces on robot-camera frames and decodes more cleanly, without new training data. The type errors on unseen sets (Fenit, ChessQ) are a data problem and are NOT expected to move much.

## What changes (one model, one seed)
- **Canonical crop** (`canon.canon_box`): the axis-aligned box of the 64 king-height rule cylinders, grown by 6%, clipped to the photo. Computed from the 4 corners, at training and at test time.
- **Two keypoints per piece** (`yolo11s-pose`, `kpt_shape [2, 3]`): centre of the base on the board, and the top. Labels from PR #19's camera model and rule heights (`ycommon.HEIGHT`), no hand labels. Boxes are still the rule cylinders.
- **Decoder** (`canon.decode_base`): the square that holds the base keypoint (image -> board homography). PR #19's IoU decoder is reported next to it on the same detections.
- **Keypoint loss scale** `kpt_oks_sigmas: [0.08, 0.08]` (Ultralytics' default for a 2-keypoint model is 0.5, which makes the keypoint loss a weak L2 over the whole box). Chosen by the pilots below.
- **Input size 800** (640 in the release), and three augmentation values: `hsv_h` 0.03, `hsv_v` 0.5, `degrees` 5.
- **Relit copies**: 25% of the training crops also appear as a dim, colour-cast, noisy copy (`canon.relight`), because the rig's light is one warm lamp.
- Unchanged: the 13,551 training boards of the release (rows of `combined_train.jsonl` stored in the repo), 40 epochs, AdamW lr0 6.25e-4, mosaic on (off for the last 10 epochs), seed 0, last epoch kept (not `best.pt`).

Because several things change at once, a win is evidence for the recipe as a whole, not for any one part. The cheap control that isolates the crop is the RELEASED weights scored with and without the crop (needs the release weights; run when available).

## Evaluation (`score_local.py`, ground-truth corners, conf 0.25, NMS iou 0.6)
Local sets only (the human-45 images are on Drive and not available here): held-out videos (1,906), ChessReD2K test (306), Fenit (299), ChessQ-30, Kripner first/last frames (518; one white king; files a-f scored).
Reference = the published numbers of the released model on the whole photo at 640 (`RESULTS.md` "YOLO11 results", column (a)). My scorer is not yet checked against them with the released weights; until it is, differences under about 1 point are not evidence.

## Success rules (fixed now)
1. **Robot camera:** on Kripner a-f frames the king's square is called occupied on at least 90% (published 77.7%) with at most 0.2 false pieces per frame.
2. **No in-domain loss:** pieces right on held-out videos and ChessReD test within 0.5 points of the published 98.54 and 99.65.
3. **Unseen sets do not get worse:** pieces right on Fenit and ChessQ-30 not below the published 70.20 and 66.94 by more than 2 points. An improvement there is reported with its bootstrap CI but is not expected.
4. **Keypoints are usable for grasping:** on ChessReD2K val the median distance between the predicted base point and the rule label is under 0.10 square (2.7 mm on the rig's 27.25 mm squares).

Rules 1 and 2 must hold for the model to be proposed as the runner's detector. Everything else is descriptive. No threshold or recipe is changed after results; deviations are dated notes below.

## Pilots (run after the rules above were written, before the full run)
Three runs of 4 epochs on 10% of the training crops, one seed each, scored on the first 120 ChessReD2K val boards (the set of rule 4), differing only in the keypoint loss scale:

| `kpt_oks_sigmas` | base point error, median / p90 (squares) | top point error, median (squares) | pieces right % (base decoder) |
|---|---|---|---|
| 0.5 (default) | 0.093 / 0.180 | 0.135 | 81.8 |
| 0.15 | 0.080 / 0.145 | 0.135 | 73.5 |
| 0.08 | 0.076 / 0.142 | 0.123 | 81.0 |

The point errors fall as the scale tightens. The pieces-right column is not monotonic, so its spread is read as run-to-run noise of a 4-epoch run, not as an effect of the scale. 0.08 is used. Because rule 4's set was seen by these pilots, rule 4 is weaker evidence than rules 1-3.
Note on rule 4: the label puts every piece on its square centre and real pieces are not, so the error has a floor above zero whose size is not known. The pilots (0.08-0.09 after 4 epochs) suggest the floor is near the 0.10 threshold; a pass by a small margin says "as good as the labels", not "2.7 mm accurate". Real accuracy needs measured positions (the rig).

## Descriptive only (not rules)
- **Our rig, nov21 frames** (`rig_nov21.py`): 33-34 frames per fixed camera with 1-2 white pieces under the warm lamp; presence and square checked by eye, type from the run notes. Added after the pilots, before the full run; no model has been scored on it. The released model's recorded calls on these frames are in each run's `pieces.json`.

## Not covered here
Fallen or tilted pieces (all training pieces are upright), the rig's own cameras (no labelled rig frames yet), and corners from a detector instead of ground truth.

## Dated deviation notes
(none yet)
