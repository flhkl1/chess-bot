# Filming the demo video (the user films it)

Part of [`REAL_ROBOT.md`](REAL_ROBOT.md) (test ladder in its section 7); code map [`../real/README.md`](../real/README.md); issue [#28](https://github.com/flhkl1/chess-bot/issues/28), PR [#38](https://github.com/flhkl1/chess-bot/pull/38).

Goal: one clear 60-90 s clip of the robot playing a full move sequence, plus the supporting shots that prove it is not a trick.

## Before you film (15 min)
- Run the test ladder (REAL_ROBOT.md section 7) to rung 8 at normal speed with no failures, with `--record out/` on, so you have
  raw footage of failures and successes too.
- Lighting: two diffuse sources from the sides (or a window plus a white card), no overhead glare on the board, no moving
  shadows. Do NOT change light between takes: the overhead verification compares frames. Turn off auto-exposure and
  auto-white-balance on the phone (lock AE/AF).
- Table: plain background; remove clutter; board clean; pieces aligned. Spare queens in slot 0 of the trays. Clock visible.
- Hide cables; tidy the leader arm and anything else not part of the story.

## Camera angles (use 2-3 cameras, 1080p30 or 4K30, tripod, landscape)
1. **Wide shot** (master): from the side and slightly above (about 35 degrees), the whole board, the arm base, the clock and a tray in frame. Keep it fixed for the whole game.
2. **Close shot of the gripper**: low, along the board, 20-30 cm from the moving piece, to show the grasp and placement.
3. **Overhead** (the robot's overhead camera): the recorder saves it; it shows the board state and is useful for a picture-in-picture of what the robot sees.
4. Optional: the wrist camera stream (recorded) as an inset during the grasp.

## What to show (shot list)
1. Title / one sentence: "IK-only chess player: no learned policy, MuJoCo-checked motion."
2. The board and the empty-hand setup (5 s), the robot at its ready pose.
3. A human move, the human presses the clock (3 s).
4. The robot's reply: approach, grasp, carry, place, retreat, clock press (20-25 s, normal speed).
5. A capture: the victim goes to the tray (10 s).
6. Castling or promotion (10 s), if it works reliably.
7. The overhead view with the move verification line `board matches` (3 s, screen capture of the terminal).
8. Closing: the final position and the number of moves played unattended.
Show failures honestly in a separate "what went wrong" clip if you have one (a grasp abort is a feature: the code stops safely).

## Recording tips
- Real run with the recorder: `... game --execute --engine stockfish --record out/`. In `out/<time>/` you get `overhead.mp4`, `diagonal.mp4`, `wrist.mp4`
  (raw camera streams, ~15 fps), `joints.jsonl` and `events.jsonl` (plan, abort, verify events with timestamps): use the
  event times to cut to the right moments.
- The recorder stops if free disk falls under 2 GB: check `df -h /` before a long game.
- Start the phone before running the command, clap once (or press Enter in view) for sync, keep recording through failures.
- Film at normal speed for the money shot, but `--slow` is fine to demonstrate the grasp clearly (you can speed it up in
  editing and say so).
- Do 3 takes of the full sequence; keep every take.
- Check the audio: the servos are loud; narrate afterwards.
