# Hybrid IK + SmolVLA king move (simulation): results and failure modes

**Status (2026-12-05): work in progress, simulation only.**
- **Best so far:** SmolVLA positions the gripper and the scripted expert closes it. This succeeds on **46%** of moves with 5 mm aim error and **31%** with 15 mm. Blind IK scores 70% and 14%.
- **The hand-off fix did nothing.** We had blamed the drops on our IK hand-off code; that was wrong (see [What we have learned](#what-we-have-learned)). The real problem is that the policy never squeezes the king.

**Not the target hardware.** This sim uses the SO-101 arm with +50/+50 mm links on a 30.9 mm-square board, not the +140/+150 mm long arm on the 57 mm board. It was not checked against the 15° all-green reach requirement. Related: the "IK engine teaches the VLA" subproject ([#91](https://github.com/flhkl1/chess-bot/issues/91)).

## Setup

- **Simulator:** Kripner/vla-chess (MuJoCo 3.12, LeRobot 0.6.1), with the SO-101 upper arm and forearm each lengthened by 50 mm.
- **Scene and moves:**
  - One king on an otherwise empty board with 30.9 mm squares.
  - Moves come from the `hard_v1` schedule: random source and target squares, and the king sits up to 8 mm off its square's centre.
- **Pipeline, per move:**
  - **A (IK):** move to a hover above the king. The hover is deliberately aimed off by up to 5 mm or 15 mm (uniform in a disk), to stand in for the external camera's localisation error.
  - **B (SmolVLA, wrist camera only):** descend and grasp. IK then lifts straight up.
  - **C (IK):** carry to above the target square.
  - **D (SmolVLA):** set the king down and release.
  - **E (IK):** return home.
- **Success** (`chess/sim/truth.py`): at the end the king stands out of the jaws with its centre inside the target square. It must never have toppled (tilt > 60°), and the move must not have timed out.

## Data and training

| | |
|---|---|
| Demonstrations | 500 scripted-expert king moves → 1,000 episodes (500 grasps + 500 set-downs). The expert succeeded on all of them. |
| Frames | 286,031 at 30 fps (about 2.6 h of motion). Each frame has one 384×216 wrist image, 6 joint positions and a 6-joint action. |
| Collection | Colab CPU runtime, 4 shards in parallel, about 1.75 h each; 1.1 GB |
| Policy | SmolVLA, 15 Hz control, 10-action chunks |
| Run 1 | 8,000 steps, batch 32 (Colab L4). Validation tip error 5.7 mm. |
| Run 2 | Run 1 plus 16,000 more steps (24,000 in total). Validation tip error 5.3 mm. |

## Results: full-move success rate (100 moves per cell unless noted)

| Method | Aim error ≤ 5 mm | Aim error ≤ 15 mm |
|---|---|---|
| IK oracle (knows the exact king position) | 100% | 100% |
| Blind IK (grasps at the aimed hover, no correction) | 70% | 14% |
| SmolVLA run 1, first evaluation | 7% | 0% |
| SmolVLA run 1, fixed evaluation (30 moves) | 27–33% | 13% |
| SmolVLA run 2, default sampling noise | 14% | 12% |
| SmolVLA run 2, half sampling noise | 26% | 14% |
| SmolVLA run 2, deterministic sampling (L4 GPU) | 29% | 20% |
| SmolVLA run 2, deterministic, rerun on a T4 GPU | 35% | not run |
| + hand-off fix (T4) | 33% | 24% |
| **+ hand-off fix + expert close (T4, best)** | **46%** | **31%** |

- **15 mm:** the best learned pipeline beats blind IK (31% vs 14%).
- **5 mm:** it is still well below blind IK (46% vs 70%).
- **Uncertainty:** with 100 moves, each rate is uncertain by about ±10 points (95% interval).
- **GPU type matters:** the same checkpoint and settings score 29% on an L4 and 35% on a T4. Small floating-point differences change the trajectories, so compare rows run on the same GPU. The three 2026-12-05 rows (rerun, hand-off fix, expert close) are all on a T4.

## Where the moves fail

Each move is counted once, at the furthest stage it reached. All columns use deterministic sampling and 100 moves.

| Outcome | 5 mm, run 2 (L4) | 5 mm, rerun (T4) | 5 mm, hand-off fix | 5 mm, fix + expert close | 15 mm, hand-off fix | 15 mm, fix + expert close |
|---|---|---|---|---|---|---|
| **Success** | 29 | 35 | 33 | **46** | 24 | **31** |
| Lifted, then lost before the target square | 36 | 30 | 30 | 18 | 27 | 17 |
| Gripped, never lifted | 16 | 18 | 18 | 18 | 12 | 20 |
| Never gripped | 14 | 13 | 13 | 6 | 24 | 13 |
| Reached the target square, set down badly | 5 | 4 | 6 | 12 | 13 | 19 |
| *Toppled, at any stage* | 31 | 26 | 26 | 26 | 32 | 21 |
| *Timed out, at any stage* | 29 | 26 | 27 | 0 | 20 | 1 |

- **Set down badly:** the king got to the target square but did not end upright with its centre inside the square.
- **Toppled** and **timed out** overlap with the rows above.

## What we have learned

1. **Sampling noise made the policy jitter.**
   - With the default flow sampling, the gripper shook 5–10 mm side to side and toppled about 85% of kings.
   - Deterministic sampling (`noise_scale 0`) fixes most of the toppling. All the run-2 numbers above use it unless noted.
2. **The grasp has almost no margin.**
   - The 30.9 mm squares cap the jaw opening, so the king grasp tolerates only about ±4 mm of error.
   - The policy's mean validation error (5.3 mm) is already larger than that.
3. **The wrist camera is not the bottleneck** ([`cam_probe_result.json`](cam_probe_result.json)).
   - A ResNet18 trained on one wrist image taken at the hover reads the king's offset from the gripper to **0.35 mm mean** (max 3.05 mm) on 1,000 test images.
   - With no camera information (always guessing zero offset) the error would be 13.4 mm.
   - This is in clean simulation only.
4. **The hand-off was not the cause of the drops (tested 2026-12-05).**
   - **What we saw:** in the video of trial 0 (e4→a5), SmolVLA grasps, IK lifts, and the king falls out about 0.5 s after the IK carry starts (frames below).
   - **What we suspected:** at each switch from the VLA to IK, `eval_hybrid.py` restarted the IK command from the *measured* joint positions. For the position-controlled gripper, a command equal to the measured jaw position means zero squeeze.
   - **The test:** restarting from the last *commanded* pose instead (`--handoff command`) changed nothing. On the same GPU it scored 33% against 35% for the old code, with the same failure counts.
   - **Why:** the policy's own gripper command was already at about the measured jaw position. SmolVLA closes the jaw onto the king but never squeezes it, so the hand-off had no squeeze to lose.
5. **The squeeze is what matters.**
   - `--scripted-close` lets SmolVLA position the jaw. Then the expert closes until the jaw stops on the king and adds a fixed preload.
   - This raised success from 35% to 46% at 5 mm and to 31% at 15 mm.
   - It also cut "lifted, then lost" from 30 to 18 at 5 mm (27 to 17 at 15 mm) and removed almost all timeouts.
   - More kings now reach the target square, so "set down badly" grew (4 to 12 at 5 mm).
6. **"Gripped, never lifted" did not change.** It stayed at about 18–20 moves with either change, and we have not yet found out why.

![VLA failure, e4→a5: held through the VLA grasp and the IK lift (14.2 s, 14.7 s), lost when the IK carry starts (15.2 s), toppled (15.3 s)](handoff_drop_e4a5.jpg)

*Trial 0, e4→a5, run 2, 5 mm aim error, before the changes above. Each panel shows the side view, the wrist camera (what the VLA sees) and the overhead camera. The king is held through phase B (VLA grasp plus IK lift, 14.2–14.7 s), slips once the IK carry starts (15.2 s), and topples (15.3 s). The expert completes the same trial. Both cases in the side-by-side video are summarised in [`video_cases.json`](video_cases.json). The video itself is not committed.*

## Next steps

1. **Replace the learned grasp with a camera-offset estimate plus an IK grasp.**
   - The probe above locates the king from one hover image to 0.35 mm, well inside the ±4 mm grasp tolerance.
   - With the exact king position, the IK grasp succeeds on 100% of moves.
   - It needs no VLA retraining.
2. Alternatively, try code as policies (suggested by the TA).
3. Move to the target hardware: the +140/+150 mm long arm on the 57 mm board.

## Where things are

- **Code:** [`src/policy/smolvla_hybrid/`](../../src/policy/smolvla_hybrid/README.md). It is an overlay on Kripner/vla-chess plus a setup script, the Colab notebook and the run scripts.
- **The 2026-12-05 evaluation:** [`src/policy/smolvla_hybrid/colab/handoff_eval/`](../../src/policy/smolvla_hybrid/colab/handoff_eval/).
- **Data, checkpoints and per-trial logs:** on the Colab account's Google Drive (`vla-chess-results/`; the 2026-12-05 runs are in `vla-chess-results/handoff_fix/`). They are not committed (1.1 GB of demonstrations).
- **Videos:** expert vs VLA side by side, one VLA success (trial 28, e2→f5) and one failure (trial 0, e4→a5). Kept locally, not committed.
