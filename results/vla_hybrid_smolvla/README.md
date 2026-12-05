# Hybrid IK + SmolVLA king move (simulation): results and failure modes

**Status (2026-12-04): work in progress, simulation only.** The learned grasp does not yet beat blind IK. The most common failure is now traced mainly to our IK hand-off code, not to the VLA. A fix is written but **not yet evaluated**.

**Not the target hardware.** This sim uses the SO-101 arm with +50/+50 mm links on a 30.9 mm-square board, not the +140/+150 mm long arm on the 57 mm board. It was not checked against the 15° all-green reach requirement. Related: the "IK engine teaches the VLA" subproject ([#91](https://github.com/flhkl1/chess-bot/issues/91)).

## Setup

- **Simulator:** Kripner/vla-chess (MuJoCo 3.12, LeRobot 0.6.1), with the SO-101 upper arm and forearm each lengthened by 50 mm.
- **Scene and moves:**
  - One king on an otherwise empty board with 30.9 mm squares.
  - Moves come from the `hard_v1` schedule: random source and target squares, and the king sits up to 8 mm off its square's centre.
- **Pipeline, per move:**
  - **A (IK):** move to a hover above the king. The hover is deliberately aimed off by up to 5 mm or 15 mm (uniform in a disk), to stand in for the external camera's localisation error.
  - **B (SmolVLA, wrist camera only):** descend and grasp. The grasp is accepted once the jaw has been stopped on the piece for 0.7 s. IK then lifts straight up.
  - **C (IK):** carry to above the target square.
  - **D (SmolVLA):** set the king down and release.
  - **E (IK):** return home.
- **Grading** (`chess/sim/truth.py`):
  - **Lenient:** at the end the king stands out of the jaws with its centre in the target square, never toppled (tilt > 60°), and the move did not time out.
  - **Strict:** lenient, and the king's base is also entirely inside the square.

## Data and training

| | |
|---|---|
| Demonstrations | 500 scripted-expert king moves → 1,000 episodes (500 grasps + 500 set-downs). The expert succeeded on all of them. |
| Frames | 286,031 at 30 fps (about 2.6 h of motion). Each frame has one 384×216 wrist image, 6 joint positions and a 6-joint action. |
| Collection | Colab CPU runtime, 4 shards in parallel, about 1.75 h each; 1.1 GB |
| Policy | SmolVLA, 15 Hz control, 10-action chunks |
| Run 1 | 8,000 steps, batch 32 (Colab L4). Validation tip error 5.7 mm. |
| Run 2 | Run 1 plus 16,000 more steps (24,000 in total). Validation tip error 5.3 mm. |

## Results: full-move success, lenient (100 moves per cell unless noted)

| Method | Aim error ≤ 5 mm | Aim error ≤ 15 mm |
|---|---|---|
| IK oracle (knows the exact king position) | 100% | 100% |
| Blind IK (grasps at the aimed hover, no correction) | 70% | 14% |
| SmolVLA run 1, first evaluation | 7% | 0% |
| SmolVLA run 1, fixed evaluation (30 moves) | 27–33% | 13% |
| **SmolVLA run 2, deterministic sampling (best)** | **29%** (strict 7%) | **20%** |
| SmolVLA run 2, half sampling noise | 26% | 14% |
| SmolVLA run 2, default sampling noise | 14% | 12% |

- **15 mm:** SmolVLA edges past blind IK (20% vs 14%), but with 100 moves per cell that gap is within noise.
- **5 mm:** SmolVLA is well below blind IK (29% vs 70%).

## Where run 2 fails (best setting: deterministic sampling, 5 mm aim error)

The stages are cumulative: a move counted at one stage also reached all earlier ones.

| Stage reached | Moves out of 100 |
|---|---|
| Gripped (both jaws on the king) | 86 |
| Lifted 15 mm clear of the board | 70 |
| Carried over the target square | 34 |
| Placed (lenient) | 29 |
| Placed (strict) | 7 |

| Failure (71 moves) | Moves |
|---|---|
| **Lifted, then lost before the target square** | **36** |
| Gripped but never lifted | 16 |
| Never gripped | 14 |
| Reached the target, placed badly | 5 |

The king toppled in 31 of the 100 moves, and 29 timed out.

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
4. **The commonest failure is mostly our hand-off code (found 2026-12-04, from the video of trial 0, e4→a5).**
   - **What happens:** SmolVLA grasps, IK lifts, and the king falls out about 0.5 s after the IK carry starts (frames below).
   - **Cause:** at each switch from the VLA to IK (grasp → lift, and lift → carry), `eval_hybrid.py` restarted the IK command from the *measured* joint positions.
     - For the position-controlled gripper, a command equal to the measured jaw position means **zero squeeze**.
     - The squeeze then ramps back to the 2-unit preload only over the eased motion, so the grip is weakest just as the carry accelerates.
   - **Why the expert never drops it:** after its close-on-stall, the expert's IK continues from its own *commanded* grip, so the squeeze never lapses. That is why the oracle scores 100% with the same carry.
5. **"Gripped but never lifted" (16)** is probably partly the same zero-squeeze lift. The rest look like grasp timeouts: the policy closes on the king but commands about the measured jaw position, so it never squeezes and the grasp is never accepted.

![VLA failure, e4→a5: held through the VLA grasp and the IK lift (14.2 s, 14.7 s), lost when the IK carry starts (15.2 s), toppled (15.3 s)](handoff_drop_e4a5.jpg)

*Trial 0, e4→a5, run 2, 5 mm aim error. Each panel shows the side view, the wrist camera (what the VLA sees) and the overhead camera. The king is held through phase B (VLA grasp plus IK lift, 14.2–14.7 s), slips once the IK carry starts (15.2 s), and topples (15.3 s). The expert completes the same trial. Both cases in the side-by-side video are summarised in [`video_cases.json`](video_cases.json). The video itself is not committed.*

## Fix written, not yet evaluated

The fix is in `chess/sim/eval_hybrid.py` of our local sim fork:

- **`--handoff command`** (now the default):
  - IK resumes from the last *commanded* pose, so the squeeze never lapses.
  - The grip it holds is never weaker than the one the VLA was commanding.
  - `--handoff measured` reproduces runs 1–2.
- **`--scripted-close`** (optional):
  - SmolVLA still positions the jaw around the king.
  - As soon as the policy starts closing, the expert's close-on-stall takes over: squeeze until the jaw stops on the king, then add the fixed preload.

## Next steps

1. **Re-evaluate run 2's checkpoint with `--handoff command`**, with and without `--scripted-close`, at 5 mm and 15 mm (100 moves each).
   - This needs no retraining: about 45 min on a T4.
   - If most of the 36 "lifted then lost" moves become successes, the VLA grasp is better than these numbers suggest.
2. If it is still below blind IK at 5 mm, **swap the learned grasp for a camera-offset estimate plus an IK grasp**. The probe above suggests the wrist camera alone can localise the king to well under the ±4 mm tolerance.
3. Move to the target hardware: the +140/+150 mm long arm on the 57 mm board.

## Where things are

- **Code:** a local fork of Kripner/vla-chess, not in this repo:
  - `chess/sim/hybrid.py`: the A–E driver;
  - `chess/sim/collect_skills.py`: demonstration collection;
  - `chess/sim/eval_hybrid.py`: evaluation;
  - `colab/vla_chess_hybrid.ipynb`: the Colab notebook.
- **Data, checkpoints and per-trial logs:** on the Colab account's Google Drive (`vla-chess-results/`), not committed (1.1 GB of demonstrations).
- **Videos:** expert vs VLA side by side, one VLA success (trial 28, e2→f5) and one failure (trial 0, e4→a5). Kept locally, not committed.
