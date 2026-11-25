# After-lift wrist check (log-only)

`ik_chess/real/lift_check.py`. During the `lift` phase the replayer hook grabs 3 wrist frames 0.53 s apart (one camera grab each) and appends
`{"event": "lift_check", "held": true|false|null, "score": ..., "bg": ..., "log_only": true}` to the run events. It never stops, slows or changes the arm
(watch-it-fail rule); `Config.lift_check = False` switches it off. `held: null` = undetermined (the background did not move, or too few frames).

## Method (geometric and temporal, no colour, no training)
The wrist camera looks down the fingers; a held piece fills the gap between the fingertips (a fixed ROI in the gripper frame) and so does not move in the
image while the board and room move as the arm lifts. Score = mean over the 2 frame pairs of the zero-shift normalised cross-correlation of the Sobel
gradient magnitude inside the ROI (gradient, so exposure and piece colour do not matter). Held if score > 0.29 and the background rows (top 45 %) did change.
Why not the cheaper cues: the jaw stalls at the queen's width on the 15:47 empty carry (position cannot see it), the fingertip colour changed at 16:01, the black
pieces sit in dim light at 18:45. Chosen on the TRAIN runs only: gradient NCC over plain gray NCC, a frame gap of 8 frames (largest train gap between
held and empty among 3/5/8/10), the threshold (middle of the best-balanced-accuracy range). Plain gray NCC and the 3/5-frame gaps had weaker train margins.

## Data and labels (nov21 wrist videos, local only: they show people; never committed)
11 runs, 15 fps, a clip from 1.5 s before to 3 s after the start of each lift (arm joints moved > 0.08 rad after the jaw closed): 15:32, 15:36, 15:47, 16:01, 16:04,
16:11, 16:12, 16:14, 16:17, 18:17 and 18:45 (5 grasps: black pawn, black pieces, a black king). Labels by eye on contact sheets: held in every cycle except the
empty carries 15:32 (queen squirted out before the lift), 15:36 (jaw stayed wide open, queen small and far between the tips), 15:47 (jaw stalled at the queen width, empty),
and 18:45 cycle 4 (black piece dropped at the lift, empty from +0.5 s). Left out as unlabelled: 18:45 cycle 1 after +1.8 s (blurred, not sure the piece is still there) and cycle 4 in +0.2..+0.5 s (the drop). A sample = one frame 0.3..2.0 s after the lift (with the 2 earlier frames). Samples at 15 fps are strongly correlated: 381 samples are about 11 runs and
16 cycles, not 381 independent trials.

## Results (`python ik_chess/scripts/lift_check_eval.py CLIPS_DIR`, threshold 0.29 fitted on TRAIN)
Split by RUN. TRAIN = 15:36, 16:01, 16:11, 16:12, 16:17, 18:45. TEST = 15:32, 15:47, 16:04, 16:14, 18:17 (never used to choose anything).

| split | held | empty | TP | FN | FP | TN | precision | recall | specificity |
|---|---|---|---|---|---|---|---|---|---|
| TRAIN | 203 | 49 | 203 | 0 | 0 | 49 | 1.000 | 1.000 | 1.000 |
| TEST | 77 | 52 | 77 | 0 | 4 | 48 | 0.951 | 1.000 | 0.923 |
| pooled | 280 | 101 | 280 | 0 | 4 | 97 | 0.986 | 1.000 | 0.960 |
| leave-one-run-out (threshold refit on the other runs) | 280 | 101 | 277 | 3 | 4 | 97 | 0.986 | 0.989 | 0.960 |

Per session (a session with a single class has only recall or only specificity): 15:xx has only empty carries, 4 FP of 78 (specificity 0.949); 16:xx only held, 156/156;
18:xx held 124/124 and empty 23/23 (the dropped black piece).
Misclassified: TEST: 15:32 frames f045, f048, f051, f052 (+1.5..+2.0 s) = false hold, score 0.30-0.32: the empty jaw's own fingertip edges and the table inside the ROI do not move.
Leave-one-run-out adds missed holds 16:04 f027 (+0.30 s, 0.32), 16:14 f027 (+0.30 s, 0.31), 18:17 f036 (+0.90 s, 0.31): the score sits just under the refit threshold.
The 15:47 and 15:36 empty carries (the cases the check exists for) are all correct.

## Limits (be honest)
- Small data: 11 runs; the margin between the classes is narrow on the first 0.3 s after the lift (held scores down to 0.31-0.34, empty up to 0.32): the threshold
  is not robust to a different scene. This is a log-only signal to collect more data with, not a safety gate.
- Only queen and pawn (white, 15-18) and black pieces (18:45) were seen; no knight, rook, king-white. Lighting: daylight/evening of one room.
- 16:xx has no empty carry and 15:xx has no held lift, so per-session precision and recall cannot be both measured; the sessions also differ in fingertip colour, so the
  session and the label are partly confounded.
- The ROI is fixed in the image, not adapted to the jaw opening. With the white fingertips (15:xx) the tips' inner edges can lie in the ROI (the 15:32 false holds).
- Timing: the evaluation clock starts at the first joint motion after the jaw closed; the hook starts at the `lift` phase tick (`phases.py`) and needs 1.07 s for 3 frames,
  which at speed 0.25 may be less than the 1-2 cm lift the brief asks for; not validated on a live run (no real robot was commanded).
- Not combined with `grip_check.py` (PR #309, jaw-position based); a joint verdict is future work.
