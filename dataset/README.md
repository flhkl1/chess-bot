# Labelled chess photo dataset

Every labelled real photo the project uses for piece recognition, in one folder: 17,091 images in 7 manifests, about 2.7 GB.
Train/val/test splits are fixed and are by video, game or episode, never by frame.

**Privacy.** The YouTube video frames (YunkerChess, ChessFlow) are in this repo on purpose, with the team's agreement. The labels are ours
(CC BY-NC 4.0), but the pixels belong to the channels, for research use only. They stay in git history forever. **This repo must stay private.**
Do not copy `images/video/` or its manifests anywhere public. See `LICENSES.md`.

## Conventions

* Board corners are in image pixels in the order **a1, h1, h8, a8** (`corners`, 4x2). Which corner is a1 is fixed by the labels, not by the picture.
* `labels` has 64 integers in index `r*8+f` (r = rank-1, f = file, so index 0 = a1, 1 = b1, 8 = a2, 63 = h8).
  `0` = empty, `1..6` = white P N B R Q K, `7..12` = black p n b r q k. `fen` is the piece-placement field of the same position.
* A single clone-light friendly layout: `dataset/images/<source>/...` and `dataset/manifests/<source>.jsonl`.

### Manifest row fields

| field | meaning |
|---|---|
| `path` | image path relative to `dataset/` |
| `source` | `yunkerchess`, `chessflow`, `samryan18`, `chessred2k`, `fenit`, `chessq`, `kripner` |
| `split` | `train`, `val`, `test` (samryan18 also has `rejected`) |
| `group` | video id / game id / episode id. No group appears in two splits |
| `licence` | licence of the source (see `LICENSES.md`) |
| `corners` | a1,h1,h8,a8 in pixels of this image, or null |
| `labels`, `fen` | 64 class ids and the placement FEN, or null |
| `validated` | how the label was obtained and checked |
| `elev` | camera elevation above the board plane in degrees, if known (null otherwise) |
| other | `f` (focal length estimate in px), `W`/`H`, `camera`, `task`, ... where known |

## Sources

| source | manifest | n | splits | size |
|---|---|---|---|---|
| YunkerChess video frames | `yunkerchess.jsonl` | 11,572 | train 10,243, test 1,329 (532 videos) | 0.87 GB for both video sources |
| ChessFlow video frames | `chessflow.jsonl` | 2,074 | train 1,382, val 115, test 577 (87 videos) | |
| samryan18 | `samryan18.jsonl` | 500 | train 484 (accepted), rejected 16 | 188 MB |
| ChessReD2K | `chessred2k.jsonl` | 2,078 | train 1,442, val 330, test 306 (official chessred2k split) | 1.4 GB |
| Fenit | `fenit.jsonl` | 299 | test only | 110 MB |
| ChessQ Test | `chessq.jsonl` | 50 | test only | 25 MB |
| Kripner SO-101 robot camera | `kripner.jsonl` | 518 (259 episodes x first, last) | test only | 70 MB |

### YouTube video frames (YunkerChess, ChessFlow)
* The images are **board crops with a 12% margin**, not full frames, so `corners` are in crop coordinates. Frames are 1 per position.
* Labels: the position's FEN comes from the source dataset. Corners and the a1 corner come from our board finder.
  A frame is kept **only if the FEN agrees with our occupancy read on at least 62 of 64 squares**. A QA sample estimates the remaining label error at <= 3.3%.
* Train = `items_cls_train_sam.json` minus samryan (10,243 + 1,382), val = `items_cls_val.json`, test = `items_test.json` (51 held-out videos). Splits are by video.
* Paths are `images/video/<yunker|chessflow>/<split>/<video>/<id>.jpg`.

### samryan18 (strictly overhead photos, elev about 90 degrees)
* FEN is in the file name, so `labels` are filled for all 500 photos. Corners come from our board finder, kept when occupancy agrees on >= 62/64 squares (484 accepted).
  The 16 rejected ones have `corners: null` (the finder's unreliable guess is kept as `corners_unreliable`) and `split: rejected`.
* `accepted` and `agree` (squares of agreement) are in each row.

### ChessReD2K
* The 1536 px copies (the originals are 3072 px squares; corners are already scaled by 0.5). File names are the ChessReD image id: `images/chessred/<id>.jpg`; `orig_file` gives the original name, `group` = game.
* Labels and corners are the official annotations. The a1 orientation is recovered by testing the 4 rotations against the piece boxes.
  The split is the official `chessred2k` train/val/test split. `elev` is computed from the camera pose.

### Fenit (test only)
* The 299 usable photos of the original release (186 dropped for unusable boards). FEN in the file name, `W` x `H` stored, corners hand-verified, `elev` and `f` from our pose estimate.
  Photos with an unusable board were dropped.

### ChessQ Test (test only, public benchmark)
* Official labels (`metadata.jsonl`, FEN order, converted to `r*8+f`). The JPEGs are downscaled copies of the originals (`orig_wh`); `W`/`H` are the stored size.
* Corners exist for the 30 photos where we eye-verified them. The other 20 have `corners: null` and are not drawn by `show_labels.py`.

### Kripner SO-101 robot overhead camera (test only)
* First and last frame of each of 259 successful episodes (one more is marked good in the move log but has no frames).
* The frames are **undistorted** with the fisheye calibration (`results/kripner_calib/overhead.json` in the main repo), because the fixed-camera grid
  (`consensus.json`) is in undistorted coordinates. Corners are that fixed-camera consensus, the same for every frame (the camera does not move).
* Label: one white king (6) on the move's `source` square in the first frame and its `target` square in the last frame, every other square empty.
  The arm parks over files g and h and hides part of those squares, so the labels there are from the move log, not read off the picture.

## View the labels

```
pip install opencv-python numpy
python dataset/tools/show_labels.py dataset/manifests/fenit.jsonl --n 6 --out /tmp/overlays    # save overlays
python dataset/tools/show_labels.py dataset/manifests/kripner.jsonl --n 6 --show               # open with feh
```
The overlay shows the 8x8 grid, a letter per piece (white letters = white pieces, black letters = black pieces) and a red dot at a1.
Every manifest was spot-checked this way before it was pushed.

## Clone light

The images are about 2.7 GB. To get the manifests and code only:
```
git clone --filter=blob:none --sparse https://github.com/flhkl1/chess-bot
cd chess-bot && git sparse-checkout set dataset/manifests dataset/tools dataset/images/fenit   # add the image folders you need
```
Without `--sparse` a blobless clone still fetches each image only when you open it. To skip the video frames entirely, do not include `dataset/images/video`.

## Results & presentation

- No deck of its own; `python dataset/tools/show_labels.py <manifest> --n 6 --show` opens label overlays in feh.
- The models trained on this data and their numbers: [piece recognition](../subprojects/piece-recognition/README.md), [RESULTS.md](../RESULTS.md) (MULTISET entries).
- Issue [#22](https://github.com/flhkl1/chess-bot/issues/22), PR #26 (merged). Growing it: the harvest (issue #27, PRs #29 and #42, in progress).
- All decks: [docs/PRESENTATIONS.md](../docs/PRESENTATIONS.md). Project index: [README](../README.md#subprojects).
