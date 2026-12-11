# set42: wrist-camera training data for the rig's own set

The piece model (PiecePose v1) was trained on whole-board views of many sets. At the rig it is run on the wrist camera, a few
centimetres from one piece of one set, with the jaws in the picture. On the looks of 2026-12-06 it found the pawn in 3 of the 14
final looks, and of the 40 pawns it found in all looks it named 10 correctly. This folder makes training data for exactly that view.

## The set

The 42 mm board is a 15 inch folding wooden board (walnut and maple squares, a walnut border with a thin light line, a seam between
ranks 4 and 5). Sets of this kind are sold under several names (A&A, AMEROUS and others) with a 3 inch king. The team has not
confirmed the brand. Heights from one side-view product picture, scaled to a 76 mm king:

| piece | K | Q | B | N | R | P |
|---|---|---|---|---|---|---|
| height, mm | 76.0 | 65.8 | 56.5 | 52.8 | 40.8 | 37.1 |
| foot, mm | 29.7 | 29.4 | 27.1 | 25.7 | 26.0 | 21.8 |

The rig's pawn measures 36 to 37 mm through the wrist camera, so the scale holds for the one piece that could be checked.

## Steps

1. `make_lib.py profiles.json OUT`: meshes from the picture's outlines. `profiles.json` holds, per piece, the left and right edge of
   its silhouette on every pixel row (foreground against the white background). Pawn, bishop and queen are lathed; the rook gets
   merlons, the king a flat cross, the knight a lathed foot under a lofted body. Three sets: as measured, 7 % slimmer, 6 % stouter.
2. `looks_rel.py SAMPLES.json OUT.json`: the real looks of a rig session as camera poses relative to the piece they looked at.
3. `render_set42.py` (Blender; wraps `../synth/render_web.py`): each image takes one real look, puts it over a piece of a random
   position, turns it about the vertical and jitters it. 1280 x 720 with the camera's own intrinsics (fx 439, fy 480: the pixels
   are not square). Three quarters of the images get this board and four fifths this set's colours; the rest keep the random
   boards and colours of render_web.py so that the model does not forget other sets. An unseen gripper around the camera throws
   its shadow on the scene.
4. `compose.py RENDERS OUT --jaws FRAMES --samples SAMPLES.json`: pastes the REAL jaws (pixels of a real frame inside two traced
   outlines), blurs close looks, adds the room's warm light, turns the frame by 180 degrees (the loop does the same before the
   model) and writes YOLO pose labels.
5. `label_real.py`: labels for the real looks from geometry (the piece's mesh at its place on the board, through the look's
   measured camera pose), not from the model under test. `eval_real.py WEIGHTS REAL_DIR` scores a model on them the way the loop
   runs it.
6. `mix42.py` writes the training list (the old PiecePose v1 data plus the wrist images three times) and `preview_aug.py` shows
   batches of it after the recipe's whole augmentation, with their labels, without training anything.
7. `eval_syn.py WEIGHTS DS --list VAL.txt` scores a model on held-out wrist renders, by kind of look and by the piece's height in
   the frame. The old model fails there as it fails at the rig (pieces 300 px and taller at input size 1280: 30 % found, 3 % named
   right; at 800: 76 % and 23 %), which is the reason to trust the renders for this fault.

## Input size

The same old model finds the pawn of a close look in 3 of 12 frames at input size 1280 and in 12 of 12 at 800 (development runs of
2026-12-06). At 1280 the piece is 300 to 400 px tall, larger than any piece of the whole-board crops the model was trained on. The
loop therefore takes `--pp-imgsz` (800 in `rig/go.sh`). The class stays wrong at every size (at most 1 of the 12 right); that part needs the data of this folder.

## Result (PiecePose v2 set42, 2026-12-06)

Fine-tune of PiecePose v1 (`pose_v1_mix`) for 10 epochs at 800 on its old 30218 images plus 3000 wrist renders three times (recipe
v1 unchanged, 2 h 3 min on the RTX 4050). Everything below at input size 800, conf 0.25, old model -> new model.

| | pieces | found | class right | false alarms |
|---|---|---|---|---|
| real looks, development runs | 31 | 30 -> 31 | 14 -> 29 | 13 -> 3 |
| real looks, held-out runs (scored once) | 25 | 25 -> 25 | 7 -> 25 | 19 -> 6 |
| of these, pre and final looks (dev / held-out) | 12 / 13 | 12 -> 12 / 13 -> 13 | 1 -> 10 / 1 -> 13 | |
| held-out wrist renders, all 12 classes | 1289 | 78 % -> 89 % | 46 % -> 72 % | |
| of these, pieces 300 px and taller | 167 | 76 % -> 98 % | 23 % -> 70 % | |

The old validation set (whole-board crops, 445 images) did not move: keypoint mAP50 0.984 -> 0.984, mAP50-95 0.915 -> 0.914.

What the real numbers do NOT show: the real looks hold one piece, a dark pawn. The other eleven classes are checked on renders only.

The base point. The places behind the real labels come from the old model's own reads during the runs, so "distance from the label"
favours the old model and cannot rank the two. Two checks that do not use the labels, on the development runs: (1) the reads of one
pick agree with each other across its looks equally well (median 0.52 mm old, 0.55 mm new); (2) against the place that fits the
pawn's outline to the image edges of all looks of a pick, the old model is 2.1 mm off in the median and the new one 1.8 mm (final
looks: 2.9 and 1.9 mm). No sign of a loss; a difference of about 1 mm between the two models is below what these checks resolve.

The simulated loop (`../../../closed_loop/sim_pick.py`, other piece meshes, 6 picks on a new seed) kept its result: 6 of 6 held at the
first try and placed standing with the old weights at 1280, with the new ones at 800 and with the new ones at 1280 (grasp error,
median: 0.7, 1.0 and 0.8 mm).

Nothing of this has run on the arm yet: not the new weights, not input size 800.

## Checks

- `render_set42.py --replay` repeats every real look with its measured pose, and `check_replay.py` lays the render's edges over the
  real frame. Board lines, border and pawn must fall on the real ones. Run it after any change to the camera code.
- `sheet` images: draw the labels from the label FILES onto the images before training on them. Three label faults of the first day
  were found this way (see the pitfalls in the project's HANDOFF).

## Labels

Classes P N B R Q K p n b r q k, two keypoints (base centre on the board, top of the axis), as in `../synth/add_synth.py`.
Two things differ from the whole-board data because the camera is so close:

- A piece whose head rises past the lens is labelled by the part in front of the lens. render_web.py drops such a piece, and from
  the wrist it is the piece between the jaws.
- The box is the one around the part of the piece inside the frame. The whole projection cut at the frame is many times too wide
  for a piece that leaves the frame next to the lens.

## Not in the repository

The product pictures, the real frames (people walk through them) and the renders stay on the Legion and on the author's disk.
The weights (`pose_v2_set42.pt`, 20 MB, sha256 `f6adbbf3b209b227d587d4d28392a120200216252f1df9826bf30aea22371878`) are in the release
`piecepose-v2-set42`. The loop's default is still `weights/piecepose-v1/pose_v1_mix.pt`; `rig/go.sh` takes the new file with `PPW=PATH`.
