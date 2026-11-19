# The IK engine teaches the VLA (subproject spec)

**Status: spec, not started.** Issue [#91](https://github.com/flhkl1/chess-bot/issues/91). Back to the [project README](../../README.md#subprojects).

## The idea

Run our IK-only chess player autonomously and record every move as a training episode for the vision-language-action policy (pi0.5). It has no learned parts, and it plays smooth, torque-limited, collision-checked moves that follow the FIDE rules ([#28](https://github.com/flhkl1/chess-bot/issues/28)). Each episode holds:
- the camera images;
- the joint states;
- the commanded actions;
- a language instruction.

We do this in simulation first, then on the real robot. pi0.5 learns from these free demonstrations, and we compare it with the engine. The user approved it on 2026-11-18. They want heat monitoring and rest breaks, simulated in advance and set conservatively.

**Why it is worth doing**
- **No teleoperation:** an unlimited supply of demonstrations, all labelled the same way.
- **Real images:** on the real robot they close the sim-to-real gap for the VLA.
- **Self-reset:** the robot knows where every piece is, so it can set the board up again and keep playing. One supervised evening at about 10 s per move gives a few thousand episodes.
- **One pipeline:** it joins our two tracks, the IK player (#28) and the pi0.5 pipeline ([#39](https://github.com/flhkl1/chess-bot/issues/39), PR #40).

## Making the VLA more than a copy of the engine

1. **Success filtering.** Keep only moves that the FIDE arbiter ([#81](https://github.com/flhkl1/chess-bot/issues/81)) and the post-move perception confirm:
   - right square, upright, no knocks;
   - FIDE-compliant handling;
   - no simulator state restores ([#88](https://github.com/flhkl1/chess-bot/issues/88)).

   Failed and aborted attempts are kept, labelled, for analysis.
2. **Recovery data.** Inject small, logged perturbations into the engine's execution, then record its corrective motion, so the VLA sees mistakes being fixed:
   - offsets on joint targets or the grasp pose;
   - a late gripper close;
   - a piece nudged off centre.
3. **Diversity:**
   - piece sets from the library ([#89](https://github.com/flhkl1/chess-bot/issues/89));
   - board sizes and borders (the long-arm board-size sweep, #31);
   - board colours, clocks and lighting;
   - camera poses within their calibration tolerance.

   Each episode records the measured scene profile (on-scene metrology) it was played with.
4. **Human top-up.** Teleoperate with the stock leader arm (`docs/LEADER_STOCK.md`, `teleop_long.py`) for what the engine can't do yet, such as knocked-over pieces ([#83](https://github.com/flhkl1/chess-bot/issues/83)).

## Data format

| Part | What it is |
|---|---|
| Dataset | A LeRobot dataset, in the same format as the pi0.5 pipeline's datasets. |
| Observations | Overhead camera, wrist camera and diagonal camera images, plus the 6 joint states. |
| Actions | Commanded joint targets at the control rate (joint space, as for LeRobot SO-101). |
| Language | Instructions such as "move the knight from g1 to f3", with capture, castling and promotion variants. |
| Episodes | One ply each: approach, grasp, carry, place, clock press, park. |
| Labels | Success labels and the arbiter's event list. |
| Metadata | Scene profile, arm calibration, servo temperatures, perturbation parameters. |

## Servo heat and rest breaks (conservative by design)

**Model.**
- **Form:** a per-servo thermal model, first-order RC. Temperature rise is driven by copper loss, which is proportional to torque squared, and it has its own heat-up and cool-down time constants.
- **Parameters:** from the STS3215 datasheet where published. Otherwise fit them on the real servo: log its temperature register through a scripted hold-load test and a cool-down.
- **Torques:** come from the engine's actual inverse-dynamics traces (`mj_inverse`, spring included). The shoulder reaches up to about 55% of stall on the worst moves.

**Simulate before running.**
1. Push long play sessions through the model, for example 2 hours of continuous games with the real move mix.
2. Read off the predicted temperature per joint over time.
3. Schedule rest breaks so the predicted peak stays well below the servo's protection threshold. The margin is set conservatively, at least 15 °C until the model has been checked on hardware.
4. During breaks the arm parks in a rest pose with near-zero shoulder torque, ideally resting on a stop.

**Monitor on the real robot.**
- Read every servo's temperature register after every move.
- Thresholds: warn, pause and cool, stop the session.
- The session resumes on its own once the arm has cooled.
- Compare the logged temperatures with the model and refit it.

## Safety for long runs

- A person is present with an emergency stop, and the anti-tip hold-down ([#61](https://github.com/flhkl1/chess-bot/issues/61)) is installed.
- Torque, speed and collision limits are the same as in simulation.
- The FIDE arbiter runs live.
- The robot pauses on any anomaly: an unexplained piece change, a knock, a temperature limit or a perception doubt.
- Agents never command the real robot. The user starts every real session.

## S0 data plan: a FIDE-scale dataset (estimate, 2026-11-19)

Goal: 1,000+ filtered episodes from IK-player games, FIDE-scale pieces (the IK sim's real piece sets, not the 1.84x lathe king), many games and sets, the held-piece oracle OFF, with recovery perturbations. Everything runs locally under dibs; no Colab units. Training waits for the user.

**Measured so far** (az95c, az_t45h; `src/ikteach/export_lerobot.py`):
- Play: 27 plies took 288 s of sim time (10.7 s per ply); the log shows about 14.6 s of wall time per ply with 4 workers. Yield: 27/27 plies ok (az95c); 47 of 56 (84%) with up to 3 retries on the long game az_t45h.
- Export: 300 to 440 frames per ply at 30 fps (7,479 frames for 25 plies). Software rendering (osmesa) manages about 0.9 frames/s per worker, so 1,200 episodes would take about 30 hours with 3 workers: not usable. NVIDIA EGL rendered 80x faster on Colab; the local rate is unmeasured, so the first export job on a GPU doubles as the benchmark.
- Disk: the stock king_reach is 218k frames in 2.8 GB; 372k frames should be about 4.8 GB. Local disk is tight (20 GB free), so export in parts and zip as we go.

**Plan**
| Item | Choice |
|---|---|
| Games | Real games, not random play: a few hundred master games from a CC0 source (the Lichess open or elite database; licence page to be checked before download) plus the famous-game PGNs in `ik_chess/games/`; about 30 sampled across openings with at least 2 castles, 1 promotion if one exists, and en passant if any. python-chess reads the PGNs; no engine is needed. |
| Piece sets | the 11 library sets (`piece_sets.json`) plus the polyhaven and khronos Staunton meshes, one set per game. |
| Boards | 57 mm squares; borders 15/25/35/51 mm; camera pose within the calibration tolerance; lighting jitter. |
| Perception | oracle OFF: `IK_HOLD_ORACLE=0` (the default) and `--mode wrist`. Recorded in every log as `hold_oracle`. |
| Perturbations | A wrapper in the generation script, not in the IK planner (another agent is editing it): a logged offset on the grasp target (2 to 6 mm), a late gripper close, or a nudge of the placed piece, on about 20% of plies. The planner's own verify and re-centre logic (`--boardscan`) does the correcting; those episodes are labelled "recovery" with the perturbation parameters in `ply_labels.json`. About half a day to write. |
| Filter | keep plies the arbiter and post-move perception confirm, with no state restore (#88); failed and aborted attempts stay labelled in `ply_labels.json`. |

**Size and time** (about 1,200 filtered episodes from about 1,350 plies):
- Play: 30 games x 45 plies x 14.6 s = 5.5 h of a 4-CPU slot; three games in parallel (3.5 GB each) is about 1.8 h wall, if dibs can place them. The machine's RAM is the limit: the queue has been 1 to 2 h long.
- Export on an EGL GPU job (needs about 1 GB of VRAM): 372k frames at an assumed 60 frames/s is about 1.7 h; the AV1 encode overlaps. If the benchmark shows less than 30 frames/s, split across two jobs.
- Total about 5 h of machine time, 0 units; to be shipped later as one zip (about 5 GB) to Drive `chess_pi05/`.

## Dataset filter (which episodes are kept)

Applied by `src/ikteach/export_lerobot.py` to every ply of every game (one ply = one episode); the rule and thresholds are also written into each part's `meta/ply_labels.json` under `filter`. A rejected ply is not exported; its reasons are listed in `ds_<chunk>_<game>_rejected.json`.

Rejected:
- planner failure or exception, a knock, a simulator state restore, an arbiter FIDE 7.4 pause;
- any arbiter **violation** of the ply (warnings such as SETTLE do not reject);
- **placement error over 10 mm** (or NaN), waived only for an injected perturbation the planner then corrected;
- **non-target displacement over 0.5 mm**: a piece not handled in the ply moved (trace-based, `touch_games.py`, valid for every planner pin);
- **unintended drag over 2 mm**: a released piece moved more than 2 mm between 0.3 s after its release and its next grasp or the end of the ply. Each drag is classified (`touch_games.py`): (a) an injected nudge perturbation, (b) the planner's own deliberate re-centring ("j'adoube") grasp of that piece, or (c) unintended. Only (c) counts here; (a) and (b) are the recovery signal and are kept, with the rule that no OTHER piece moves more than 0.5 mm still applying to the whole ply.

Kept with a logged warning (`warnings` in the label, e.g. `drag_1.4mm`): **unintended drag from 0.5 to 2 mm**. Small king and rook drags of this size occur on every planner pin tried; rejecting them would remove a large share of the castles, which are already scarce, and the planner fix is the right place to remove the mechanism. The placement-error gate still applies to those plies.

Every episode also records its planner pin (`ik_pin_commit`), the arbiter commit that audited it, `hold_oracle`, whether the board scan was on, and whether it is a `recovery` episode (an injected, logged perturbation).

## Steps

| Step | What | Done when |
|---|---|---|
| S0 (sim) | LeRobot exporter for IK-player games; self-reset (set up the start position from any position); perturbation injection; success filter; thermal model run over long sessions | 1,000+ filtered episodes across diverse sets and boards, with a rest-break schedule |
| S1 (sim) | Fine-tune pi0.5 on Colab, then a closed-loop eval in sim against the engine | VLA vs engine table: success, first-try success, knocks, FIDE violations, time per move, unseen sets and boards |
| S2 (real) | Calibration; short supervised sessions with temperature logging; fit the thermal model; then longer sessions with scheduled breaks | real episodes per hour, filter yield, measured thermal margin |
| S3 (real) | Fine-tune on real data; compare sim-only, sim plus real, and real-only training | the real-robot VLA vs engine table |

## Resources

- **Training:** Colab A100 or L4. Estimate units before every run, print a heartbeat at least every 3 minutes, have each runtime release itself, and keep the unit watchdog running.
- **Simulated data generation:** local dibs jobs, or Colab with the NVIDIA EGL fix from PR #40.
- **Hardware:** the long follower arm, the three cameras, and the stock leader for top-ups.

## Dependencies

- IK player (#28): smooth planner, FIDE castling, honest retries (#88).
- Arbiter (#81); piece sets (#89); on-scene metrology; resting pose.
- pi0.5 pipeline (#39 and #40; PaliGemma licence accepted 2026-11-18); anti-tip (#61); recovery (#83).

## Open questions

- Episode granularity: one ply, or sub-skills (grasp, carry, place, press) with their own instructions?
- Action space: joint positions, as now, or end-effector deltas?
- How much perturbation data does the VLA need to learn recovery?
- The STS3215 thermal parameters: are the datasheet values enough, or do we need measured ones?
