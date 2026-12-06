# Real check: wrist-camera probe on the LONG follower, hand-guided (needs-robot, about 30 min, refs #21, #400 section E)

> **NOT YET RUN ON HARDWARE.** The offline half (`ik_chess/ik_chess/perception/long_probe.py`) is unit-tested (`ik_chess/tests/test_long_probe.py`, 9 tests, incl. a real LeRobot-dataset round trip). The long-arm pose chain (joints -> FK -> hand-eye -> board) has never been checked on a real long-arm frame: **the overlay picture in step 8 is the gate**. The reader was never run on a real close-up wrist frame either.

**Why:** when the fixed cameras are unsure about a square, a close-up from the wrist camera may settle it. On paired photos only (PR #25) boards fully right went 89% to 94% with 1 probe and 97% with 4. This session gives the first real wrist frames of known boards.

**No new motion code.** You hand-guide the leader; the arm moves only through `record_long.py` (same three stages as `teleop_long.py`), which records wrist + overhead video and the joint state. Everything after that is offline on the laptop. Wrist camera = Jack's, on the gripper, hand-eye `calib/wrist_hand_eye.json` (unchanged by the conversion).

## Before (only if #400 section C is done)
Calibration, stages 1 to 3 and the hover check done, clamp T11 passed, **slow motion only**, powered `shoulder_lift` stays at or above -55 deg, E-stop in reach. If any of that is open, do not start; do the probe after it.
- Lamp: write down its name and lux (phone app). Cameras locked (exposure, white balance). Overhead camera must not move from the first corner touch to the last position.
- Wrist focus must be the calibrated one (autofocus off, focus 750). `record_long.py` does not set it: `v4l2-ctl -d /dev/video<wrist> --set-ctrl=focus_automatic_continuous=0,focus_absolute=750` (check the control names with `v4l2-ctl -d ... -l`; unverified on this camera). Check one wrist frame is sharp on a board square before recording.
- Board clamped, a1 at the robot's a1 corner. Pieces from one set only.

## Recording (the three stages, then live)
Find the ports and camera indexes first (`ls /dev/ttyACM*`, `v4l2-ctl --list-devices`). One recording command per episode, so you have time to set up the next position between them. Same dataset every time (`--resume` after the first).
```
D=~/.cache/claude-scratch/probe/data/probe_20261203          # about 100 MB per 2 min episode: check df -h / first
python src/robot/arms/leader_stock/record_long.py --leader-port <L> --follower-port <F> --dataset-repo-id local/probe_20261203 --dataset-root $D \
   --task "<position name>" --overhead <N> --wrist <M> --num-episodes 1 --episode-time-s <S> [--resume] --dry-run            # stage 1, then --check-only --i-am-at-the-robot, then live --i-am-at-the-robot
```
`record_long.py` records the arm, so connect with the arm resting on its stops or in your hand, as in USER_CHECKLIST section 7 step 4.

**How to hold:** start each episode with the arms in READY and **wait 3 s** (that parked frame is the fixed-view baseline: the arm hides squares while hovering). Then move slowly to each target and **hold still for 3 s** (count it). The tool finds the stills itself, so no keypresses. Camera 9 to 15 cm from the squares you target (a 27 mm square must be at least 70 px: the camera must be within about 17 cm of it), tip at least 3 cm above the tallest piece (king 53 mm): never touch a piece. The gripper stays open and never closes.

| # | Episode | `--task` | `--episode-time-s` | What | Time |
|---|---|---|---|---|---|
| 0 | corner touch, EMPTY board | `touch` | 45 | tip on the playing-area corner of a1, h1, h8, a8 in that order, 3 s each (also a check of the long arm's reach to all four) | 3 min |
| 1 | `italian_open` (32 pieces) | `italian_open` | 120 | hover 5 targets, below | 5 min |
| 2 | `crowded_mixed` (30 pieces) | `crowded_mixed` | 120 | hover 5 targets, below | 5 min |
| 3 | `tall_endgame` (11 pieces) | `tall_endgame` | 90 | hover 3 targets, below | 4 min |
| 4 | `crowded_mixed` again, lamp dimmed (note the lux) | `crowded_mixed_dim` | 120 | same 5 targets | 5 min, only if time |

Set each position up from the diagram printed by `python -m ik_chess.perception.known_capture plan --coverage ... --positions ik_chess/docs/wrist_look/positions.json` or from the FENs in `ik_chess/docs/wrist_look/positions.json` (white at the bottom). **Check it twice: a wrong setup is read as the reader's error.** Never nudge a piece after the episode starts.

Targets, in this order (rank 8 hovers are the steep view for the overhead camera; pawn against bishop, Q/K/B are the known confusions):
- `italian_open`: c4+e4 (white bishop next to pawns), d1+e1 (queen, king), f6+e5 (knight, pawn), c8+d8+e8 (steep far rank: bishop, queen, king), a7+b7 (pawn row).
- `crowded_mixed`: d3+e3 (two white bishops beside knights and pawns), c7+e7 (black queen, bishop), e6+f6+e5 (bishop, knight, pawn), c1+c2+d1 (king, queen, rook), c8+d8 (steep far rank).
- `tall_endgame`: d4+d5 (queen against queen), g8 (king, far rank), d1+g1 (rook, king).

Tell the tool nothing else: no labels, no keypresses. About 25 to 30 min of the user's time in total with episodes 0 to 3, 35 with the dim one. (Stop after episode 1 if anything looks wrong: look at the frames first, see step 8.)

## Offline, right after (laptop, agent can do it; `export PYTHONPATH=$PWD/ik_chess TMPDIR=<scratch>`)
```
P="python -m ik_chess.perception.long_probe"; C=calib/lerobot/robots/so_follower/so101_long_follower.json
$P stills $D --out $O --follower-calib $C                 # stills + frames + FK tip per still (minutes, CPU)
$P touch $O/stills.json --episode 0 --out $O/board_base.json   # prints square size (about 27 mm) and the worst corner residual: above 2 mm, redo episode 0
# overhead corners: click a1,h1,h8,a8 on $O/frames/ep001_s00_overhead.jpg (raw px), one set per position if the camera moved
$P build $O/stills.json --board-base $O/board_base.json --overhead-corners "x,y;x,y;x,y;x,y" --episode 1 --position italian_open --fen <FEN> --out $O/sess --lamp <name> --lux <lux>
```
8. **LOOK at `$O/sess/overlay_*.jpg`** (green grid projected through the long-arm chain). If the grid is not on the real squares (more than about a third of a square off) the hand-eye / joint mapping / board frame is wrong: stop, do not score, post the picture on #21.
9. Score (reader weights are not in git: `rclone copy Pathfinder:chess_data/archive/scratch_20261202/percep-model/train13_B_full/squares13.pt ~/.cache/claude-scratch/percep-model/train13_B_full/`, 175 MB):
```
dibs submit --title "Score the wrist probe on the real long-arm boards" --cpus 2 --mem 4G --vram 1500M --time 20m -- env PYTHONPATH=$PWD/ik_chess python -m ik_chess.perception.long_probe score $O/sess --out $O/score --ckpt .../squares13.pt --calib ik_chess/docs/wrist_look/reader_calib_B_full.json
```
`$O/score/wristlook_scores.md` has, per position, the reader on the fixed view alone and fixed plus wrist probes (trigger rules p<0.9, p<0.99, least certain 4/8, and all views), pieces right, boards right, looks per board; `per_square.json` and the last section list the **per-square fixes, the NEW errors, and the confidence of every flagged square before and after**.

## Limits and what this does NOT test
- "Fixed view" is the **overhead camera only** (`record_long.py` has no diagonal camera). Its baseline frame is the parked episode start, with the arm in READY.
- Frames come from the dataset's lossy video, not raw JPEGs. Poses assume the unchanged hand-eye and the joint mapping of `teleop_long.py` (`follower deg -> model rad`); the follower's `joint_residual_deg` is not applied.
- Three boards is not a rate: it shows whether the path works and where the reader reads a real close-up wrongly (the reader has never seen one). Pass and fail rules: as in `docs/REAL_CHECK_WRIST_LOOK.md` (stock arm, autonomous), same scorer.
- Not covered: the planner choosing its own poses, a trigger inside a live game, and any autonomous long-arm motion.
- Captured frames show people only if someone is in view: keep them local, never in a PR.
