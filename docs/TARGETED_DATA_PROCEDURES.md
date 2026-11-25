# Targeted real data: label procedures, checks, tags and split rule (percep-data, 2026-11-24)

Goal (failure-driven learning): real labelled boards aimed at the reader's top piece-type modes (other_type, pawn_to_bishop, qkb_mixup), measured in NEW DISTINCT SETS (set + board + light + angle), not rows. Real pixels only; sources that allow automated access; licence per item; images on Drive, manifests in git.

## Per-source label procedure (written), automatic consistency check, overlay sheet
| source | procedure | automatic check | sheet | label_source |
|---|---|---|---|---|
| Roboflow COCO export (boxes by the dataset author) | `rf_download.py` (smallest raw export) -> eye check of 20 box overlays -> `boxlabel.py --source rfcoco` (loader refuses a project unless all 12 class names map to a piece): BoardNet corners, box bottom-centre through the homography -> 64 labels | accept only if box occupancy agrees with the reader occupancy on >= 62/64 squares with a 6-square rotation margin, a1 is a dark square, pawn rule (no pawn on rank 1/8, white pawns lower than black); everything else is queued, never guessed | `qa_sheet.py` overlay of every accepted board | `roboflow_boxes` |
| CC photos (Commons/Openverse) | candidates -> BoardNet detect + geometry gate + alternation SNR + novelty/museum screen -> prefill (two readers) -> `label_ui` (user confirms all 64 squares) -> review chain on disagreements | gate, `board_check.py`, eye check of the grid sheet before serving | `queue_sheet.py` | `human` |
| LeRobot / LaCrosse / other photos | same as CC | same | same | `human` |
Rule: nothing is served to the user that a person has not looked at on the grid sheet; novelty, museum, multi-board, figurative sets go to `held_out_novelty`.

## label_source values
`human` (every square confirmed per square by the user), `human_confirmed_prefill`, `roboflow_boxes`, `prefill_unreviewed`. Only human / human_confirmed_prefill squares enter any held-out number or gate; percep-model excludes roboflow_boxes and unreviewed prefill from tuning and from its fit half.

## Tags on every new board
`set` (physical set), `board`, `light`, `angle_bin`, `physical_type` (small magnetic/travel set, close-up, oblique, orange/brown or low-contrast colour pairing, ...), licence, author, URL.

## Split rule (percep-model)
Human-45 is split by group (src|author/dataset/title): half fit, half held out. A new board is HELD OUT if it comes from the same author, physical set, video/channel session or look (board + set + lamp) as any held-out board; ties go to held-out. New distinct sets: sort set ids, shuffle with seed 0, first half train, second half reserve for ever. No board moves between halves after a model has seen a held-out result. Always held out: Fenit, ChessQ, Kripner, Yunker/ChessFlow test videos.
