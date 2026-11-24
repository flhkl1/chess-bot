# YOLO11 base for chess recognition (`src/pieces/yolo/`)

Two Ultralytics YOLO11 models as an alternative base to BoardNet + per-square ViT-S, scored on the same test sets against the current best (multiset ViT-S upright).

- `yolo11s-pose`: one class `board`, 4 keypoints a1, h1, h8, a8 (orientation is part of the label; horizontal flip disabled, see RESULTS.md).
- `yolo11s` detect: 12 piece classes; boxes are derived from the board homography with a documented cylinder-projection rule (`ycommon.py`: `camera`, `piece_box`, `decode`).
- Decoder: each detection goes to the square whose rule box (same class) has the highest IoU; most confident wins per square.

**Licence note: Ultralytics is AGPL-3.0.** It is only imported here (installed with `--no-deps` into a separate `--target` directory so the shared venv is untouched); no weights, images or generated labels are committed. Shipping these models in the robot software brings the AGPL terms with it.

## Files
`ycommon.py` (loaders for every set, camera, box rule, decoder, view angles) | `build_dataset.py`, `build_pose2.py` (symlinked datasets) | `train_yolo.py` + `watchdog.py` (resumable training; the watchdog restarts a frozen trainer from `last.pt`) | `infer.py` (store raw detections) | `score_sets.py`, `score_kripner.py`, `scorelib.py` (CPU scoring) | `roundtrip.py` (decoder round trip on ground-truth boxes) | `qa_boxes.py` (box-rule QA sheets) | `bench_speed.py` | `deck.py` | `examples.py` (example photos with every square marked right or wrong) | `auto_boardnet.py`.
Run from the data checkout (the directory that holds `data/` and `results/`); dataset, runs and weights live outside git under `yolo_work/`, `yolo_weights/`.

## Results & presentation
- **Deck:** `results/pieces/yolo/feh/` (18 numbered PNG slides, overview first, built from the pose-1 + detect scores; captions in `results/pieces/yolo/feh/captions/<same name>.txt`). **Local only, not committed** (it shows YouTube frames; the folder is in `.gitignore`).
- **Open it:** `feh --auto-zoom --draw-filename --info 'cat results/pieces/yolo/feh/captions/$(basename %f .png).txt' results/pieces/yolo/feh/*.png`
- **Regenerate:** from the data checkout, `python <worktree>/src/pieces/yolo/deck.py --tag <tag>` (needs `results/pieces/yolo/scores_<tag>.json`, `kripner_<tag>.json`, `speed.json`; produced by `infer.py` -> `score_sets.py` / `score_kripner.py` / `bench_speed.py`).
- **Example photos deck:** from the data checkout, `python <worktree>/src/pieces/yolo/examples.py --tag s --variant a` (`--variant br` = fully YOLO) -> `results/pieces/yolo/feh_examples_<variant>/`: 12 test photos per set on sheets of 6, each square green (right) or red with "said/true" (wrong), and the true share of fully right / 1-3 wrong / 4+ wrong photos on the overview. Needs `WORK/preds/<tag>/*.pkl` and `scores_<tag>*.json`; uses `rows_<tag>/` when present. **Local only** (YouTube frames). Open: `cd results/pieces/yolo/feh_examples_a && feh --auto-zoom --draw-filename --sort name --info 'cat captions/$(basename %f .png).txt' *.png`
- **RESULTS.md entries:** "2026-11-17: YOLO11 BASE (branch `yolo`): box rule, splits, design", "YOLO scoring design", "YOLO-pose round 1", "YOLO11 results" (further entries are added as models are scored).
- **Pose-2 follow-up (pending dibs job 405):** `run_pose2_followup.sh` re-runs inference and scoring with the retrained board model (tag `s2`); then `deck.py --tag s2`.
- **PR / issue:** draft PR #19 (flhkl1/chess-bot), bead cb-19, tracking issue #9; progress comments on the PR.
- **Related subprojects:** `src/pieces/multiset` (the ViT-S baseline and its data), `src/pieces/real` (ChessReD2K, ChessQ and Fenit evaluation, BoardNet), `src/pieces/overhead` (Kripner robot frames and `eval_king.py`), `src/pieces/rules` (legal-move layer, all-fetched-frames eval).
