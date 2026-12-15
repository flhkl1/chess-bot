# Where the seconds and the millimetres go: 2026-12-08 evening

Sources: yuan-closed-loop/out/stockfish11..14.log, dxc4_hop, kxe7_hop (+ looks.jsonl), and the runner's recordings
(chess-bot-long-arm/runs/<id>/events.jsonl = plan events, joints.jsonl = every streamed tick with command, measured joints, phase).
The logs have no timestamps on their lines, so times come from the runner's plan events and joint ticks (each runner segment
matched with the stream that followed it). Waits (board-state confirm, the inside of a look) are not timed here; the tracer
(CL_MAIN=traced_play_loop.py) times them from now on. (Written by the tracing subagent; saved by the main session.)

## The five things that matter

1. The open-loop planner's "planned in N s" line only counts one of several full plans. Measured planning time (from the end
   of the previous stream to the plan event):

   | Move | Log says | Measured | Why |
   |---|---|---|---|
   | Qc8 (d8c8), stockfish11 | 28.2 s | 203.9 s | the kept plan is a placement retry (no "verified" line) |
   | Ne7 (g8e7), stockfish14 | 21.2 s | 67.7 s | the same pattern |
   | Kxe7 (e8e7), stockfish14 | 21.9 s | 53.7 s | not-worse check: a plain re-plan + 2 measurements on the stream |

   The twin trace of a queen move (d8e7, tracer dry run, 23:43) shows the mechanism: the first plan (40.2 s) predicted the
   queen would land 6.9 mm from the centre (> PLACE_TOL_MM 3), so _retry_for_placement planned the whole move 4 more times with
   other put-down headings (36.7, 38.6, 48.4, 43.6 s) and kept the 4.6 mm one: 207 s, five full plans. IK: 128 s of it (16,557
   solves, 15 % converge, 5.3 M residual evaluations); inside one 40 s plan the grasp search takes 25.7 s, the twin's
   smoothing + simulation 10 s.

2. The 1.6 rad/s speed cap stretches every runner segment 3-5x (retime() scales a whole segment by its peak joint speed):
   leave home planned 2.1 s -> streams 9.3 s (x0.26); go home 2.6 s -> 11.6 s; the Qc8 move 9.1 s -> 52.1 s (x0.21).
   Over tonight's runs the arm streamed 381 s for 152 s of planned motion. The loop's own jogs run at ~1.1x their plan.

3. A closed-loop pawn move: c7c5 92.8 s = 25.7 s planning (28 %: 16 jogs ~1 s each through the twin's plan_tcp_jog, plus
   9 s for the leave-home / hover / go-home plans) + 52.5 s streaming (57 %: leave home + go home alone 20.9 s, 16 s of it the
   speed cap) + 14.6 s looks, settles, jaw, decisions (16 %: ~1.2-1.4 s per look, 8-10 looks; 3 frames + corner and piece
   nets on the CPU per look).

4. Failures before or after the grasp, not in the loop's own error:
   - Bxc3+: tracking abort (12.3 deg), then the servo bus died ("Failed to sync"); before it, 129 LeRobot "goal clamped"
     warnings, all elbow (goal held 1.7-3.6 deg short).
   - dxc4: hover plan rejected (TCP 119 mm under the 120 mm floor), then E-STOP.
   - Ne7: the loop stopped at the pick after 37.7 s (no holdable orientation at the destination).
   - Kxe7: second grasp checkpoint closed on nothing, then go home refused 3 times ("path starts -7.1 mm inside a piece").
   - kxe7_hop: no level-jaw orientation reaches the king's 55 mm grasp on e8.

5. Where the millimetres come from:

   | Source | Size | Seen where |
   |---|---|---|
   | Kinematics + hand-eye model (FK vs camera, first look of a hop) | 4.8-8.2 mm | 6.0, 5.9, 5.1, 4.8, 8.2, 5.1 |
   | Command vs FK of the measured joints (droop, standing error, model) | 3-17 mm xy, up to 18 mm z | every look |
   | Camera tracking after the first look | 0.7-3.2 mm | tracked looks |
   | Landing (post-release look) | 4.3 mm (c5: -4.29, +0.55), 2.9 mm (dxc4: -2.78, -0.65) | both -x by 2.8-4.3 mm |
   | Jaw close | cmd -7.0 deg reads -3.0; eased -5.0 reads -2.6/-2.7 | grasp-check gap 2.7 deg (1.5 needed) |
   | Runner jaw vs the twin | the real jaw stalls 3.8-4.5 deg wider than the twin's hold (2.4 vs -1.8, 1.6 vs -2.9, -1.3 vs -5.1) | every runner grasp |
   | Stream tracking | elbow worst 4.2-5.1 deg, wrist flex to 4.6, pan to 3.9 | transits at x0.26 included |
   | Runner clearance after the search | 5.01 mm (g8e7 retreat), 11.77 (e8e7), 50 (d8c8) | searches 4.06->25.09, 4.36->5.27, 3.56->12.2, 4.86->25.0 mm |

## Per move

| Run | Move | By | Total | Planning | Streaming (planned) | Other | Notes |
|---|---|---|---|---|---|---|---|
| stockfish11 | c5 | loop | 92.8 s | 25.7 s | 52.5 s (30.5) | 14.6 s | 16 jogs: 16.7 s plan, 28.4 s stream; landing 4.3 mm |
| stockfish11 | Qc8 | runner | 268.4 s | 203.9 s (log 28.2 + 3.0) | 61.4 s (11.2) | ~0 | move streams 52.1 s at x0.21 |
| stockfish12 | Bxc3+ | failed | | 13.7 s | 31.6 s (23.5) | | tracking abort, bus lost, 129 elbow clamps |
| stockfish13 | dxc4 | failed | | 25.6 s | 54.8 s (22.2) | | hover under the floor, E-STOP |
| stockfish14 | Ne7 | loop, then runner | 171.3 s | loop 37.7 + runner 74.6 s | 59.1 s | | go home first 15 s; plan 67.7 s (log 21.2) |
| stockfish14 | Kxe7 | failed | | 53.7 + 13.8 s refused go-homes | 58.1 s (18.1) | | 2nd checkpoint missed |
| dxc4_hop | d5-c4 | loop | 67 s (with start-up) | 13.5 s | 30.8 s (17.9) | 22.7 s | landing 2.9 mm |
| kxe7_hop | Ke8 | stopped | 50 s | 15.9 s (go home plan 8.6) | 17.8 s (7.6) | 16.3 s | no level-jaw orientation |

Person's moves were seen 5-61 s after the previous ply (the board-state service needs 3 fresh reads, ~2.5 s each: about
7.5 s after the hand leaves at the earliest). Stockfish thinks 1.0 s.

## Per segment type

| Segment | Plan (log) | Streamed | Planned | Scale |
|---|---|---|---|---|
| leave home (x8) | 2.8-3.3 s | 7.1-9.4 s | 2.1 s | x0.26-0.32 |
| go home (x6 executed) | 2.5-8.6 s | 6.7-11.6 s | 1.6-3.5 s | x0.21-0.47 |
| hover | 1.2-5.7 s | 1.8-7.9 s | 1.2-2.1 s | x0.38-0.73 |
| jog (closed loop, x46) | 0.1-5.2 s | ~1.1x the plan | 0.2-3.4 s | x1.00 |
| move (runner) | 21.2-28.2 s printed, 53.7-203.9 s measured | 38.8-52.1 s | 9.1-16.0 s | x0.21-0.31 |

## Twin evidence (trace_dry, 23:43, ideal looks, no motion streamed)

| Ply | Move | By | Twin time | Biggest states |
|---|---|---|---|---|
| 1 | e5 | loop | 17.3 s | go home 3.3, leave home 3.0, descend 2.5, looks 2.2 (x7), post look 1.6, place 1.6 |
| 3 | Qe7 | runner | 207.4 s | 5 full plans (40.2/36.7/38.6/48.4/43.6 s), placement retries 167 s |
| 5 | Nf6 | loop | 33.8 s | hover 9.7 (the hover plan alone), descend 6.1, leave home 5.2, go home 4.2 |

## What the trace measures from the next game on

CL_MAIN=traced_play_loop.py -> run_logs/trace/<time>_<name>.jsonl (the panel's Observe tab, Pipeline card;
python3 ~/Desktop/chess/remote-panel/trace_view.py [FILE] prints it). Per move and state:
- the exclusive time, split into planning, motion, looks, checks, engine and waits;
- every plan, with attempts, placement retries, the not-worse check and the clearance search (from/to mm, work vs budget),
  IK solves / converged % / residuals / residual evaluations, twin simulation and clearance-check time;
- every stream: planned / expected / actual time, speed-cap scale, pacing, worst tracking per joint, deviation mm,
  LeRobot goal clamps, grasp checks vs the plan;
- every look: frame wait, corner net, board fit, piece net and log time, camera vs prediction, residual vs command,
  piece read shift, rms px;
- every jaw command and reading, the grasp check's gap, the landing error, the board-state confirm and the person's wait.

Additional finding (main session): every closed-loop run tonight logged "perception on cpu" (YOLO looks on the CPU, not the GPU).
