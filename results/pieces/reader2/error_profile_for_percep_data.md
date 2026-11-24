# Reader error profile for data collection (percep-model, 2026-11-24)
Source: new 13-class DINOv2-B (26,445-board train), calibrated, ground-truth corners, final labels @61344792. Files: results/pieces/reader2 (errors per square in the gallery dirs, see below).


## human45: 45 boards, 2839 labelled squares, 1053 occupied squares, 288 errors

| mode | errors | per 1,000 occupied squares | boards affected | p>=0.9 | far half |
|---|---|---|---|---|---|
| other_type | 131 | 124.4 | 27 | 58 | 53 |
| pawn_to_bishop | 60 | 57.0 | 19 | 39 | 30 |
| qkb_mixup | 52 | 49.4 | 27 | 24 | 27 |
| piece_read_empty | 28 | 26.6 | 9 | 11 | 14 |
| dark_to_king | 8 | 7.6 | 8 | 8 | 3 |
| side_flip | 5 | 4.7 | 2 | 2 | 1 |
| empty_read_piece | 4 | 3.8 | 2 | 1 | 3 |

pawn_to_bishop true>predicted pairs: p>b 32, P>B 24, P>b 4
  by set/source: cc20 37, lacrosse12 15, lerobot13 8
  by board size (px per square): 20-35px 3, 35-60px 18, >=60px 39
  glare-tagged 2, small-board-tagged 0

qkb_mixup true>predicted pairs: B>Q 10, k>b 7, b>k 6, q>k 6, K>B 4, Q>K 4, k>q 4, Q>B 3, K>Q 3, b>q 2, q>b 2, Q>k 1
  by set/source: cc20 24, lacrosse12 18, lerobot13 10
  by board size (px per square): 20-35px 2, 35-60px 15, >=60px 35
  glare-tagged 1, small-board-tagged 0

other_type true>predicted pairs: P>R 17, p>r 15, B>P 11, R>Q 5, P>Q 5, n>q 5, b>p 4, n>r 4, q>r 4, n>k 4, B>R 4, R>P 3
  by set/source: lacrosse12 64, cc20 49, lerobot13 18
  by board size (px per square): 20-35px 2, 35-60px 35, >=60px 94
  glare-tagged 0, small-board-tagged 0

## fenit_chessq(unseen): 329 boards, 21056 labelled squares, 4685 occupied squares, 897 errors

| mode | errors | per 1,000 occupied squares | boards affected | p>=0.9 | far half |
|---|---|---|---|---|---|
| other_type | 124 | 26.5 | 69 | 57 | 34 |
| pawn_to_bishop | 149 | 31.8 | 61 | 87 | 81 |
| qkb_mixup | 164 | 35.0 | 113 | 98 | 84 |
| piece_read_empty | 17 | 3.6 | 11 | 0 | 11 |
| dark_to_king | 9 | 1.9 | 8 | 4 | 1 |
| side_flip | 387 | 82.6 | 65 | 324 | 310 |
| empty_read_piece | 47 | 10.0 | 36 | 20 | 38 |

pawn_to_bishop true>predicted pairs: P>b 71, p>b 60, P>B 18
  by set/source: fenit 127, chessq 22
  by board size (px per square): 35-60px 7, >=60px 142
  glare-tagged 0, small-board-tagged 0

qkb_mixup true>predicted pairs: k>b 42, k>q 34, q>b 18, q>k 17, K>Q 15, Q>k 7, K>q 5, b>k 4, Q>b 4, Q>K 3, K>b 3, B>Q 3
  by set/source: fenit 141, chessq 23
  by board size (px per square): 20-35px 1, 35-60px 16, >=60px 147
  glare-tagged 0, small-board-tagged 0

other_type true>predicted pairs: N>P 12, r>b 12, p>k 11, n>p 9, n>b 9, N>B 8, P>Q 8, b>p 6, p>r 5, R>Q 4, p>n 4, r>q 4
  by set/source: fenit 92, chessq 32
  by board size (px per square): 35-60px 20, >=60px 104
  glare-tagged 0, small-board-tagged 0


Note on board types: errors are NOT concentrated on small boards by pixel size (most error crops are >= 60 px per square; the human-45 are mostly high-resolution phone photos); the physical type (small magnetic/travel set, close-up, oblique, orange/brown set) is only visible in the gallery thumbnails, so please tag it per board rather than infer it from pixels.

## Held-out protocol
- Held-out half of the human-45: `src/pieces/reader2/human45_split.py` (deterministic: groups = `src|author-or-dataset-or-title`, seeded shuffle of the sorted group list, first half = fit, second half = held-out). Board ids: `results/pieces/reader2/human45_split_ids.json` (fit 17 boards, held-out 28; 7 boards I had looked at while building tools are flagged `seen`).
- Always held out, never used for training or tuning: Fenit, ChessQ, Kripner, the Yunker/ChessFlow test videos, and every board of a human-45 held-out group.
- RULE for new boards: a new board is HELD OUT if it comes from the same author, the same physical set, the same video/channel session or the same look (same board + same set + same lamp) as any held-out board; ties go to held-out. New boards from sets/authors not seen in the held-out groups may go to training. To keep an unseen gate reserve, split the NEW distinct sets by the same rule: sort the set ids, shuffle with seed 0, first half train, second half reserve (held out for ever). Never move a board between halves after a model has seen the held-out result.
## Per-square source tag
Yes please: tag every square (or board) with `label_source` in {human, human_confirmed_prefill, roboflow_boxes, prefill_unreviewed}. Only `human` / `human_confirmed_prefill` squares enter any held-out evaluation or gate number; roboflow_boxes and unreviewed prefill labels may be used for training only if you want, and I will exclude them from tuning and from the fit half. Also tag set, board, light and angle bin as you proposed.
