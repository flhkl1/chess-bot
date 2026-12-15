# Incidents, game vs Stockfish, 2026-12-08 evening (long arm, wooden set, 42 mm board)

Every failure of tonight's game: what happened, the cause (confirmed or suspected), how it was recovered, and the fix status, with
the data to look at. Times are local (PST) and approximate to the minute. Logs live in `~/Desktop/chess/yuan-closed-loop/out/`:
the game's `<name>.log`, frames and `looks.jsonl` / `play_loop.json` in `out/<name>/`. Single hops: `out/<name>.log`. Runner
recordings (joints, events, camera mp4s) are in `~/Desktop/chess/chess-bot-long-arm/runs/<timestamp>/`. Board state:
`run_logs/board_state/` (service.log, state.json). Kernel/USB: `journalctl -k --since ...`.

Game moves so far: 1.e4 e6 2.d4 d5 3.e5 b6 4.Nf3 Bb7 5.c4 Bb4+ 6.Nc3 c5 7.Bg5 Qc8 8.Bd3 dxc4 9.Bxc4 Ne7 10.Bxe7 Kxe7 11.O-O cxd4.
Planner per arm move and the reason: see the table in the session (closed loop = Yuan's wrist loop, `run_real.hop`; runner = the
open-loop planner, `Session.robot_move`).

## Hardware / setup

| # | Time | What | Cause | Recovery | Status |
|---|---|---|---|---|---|
| H1 | 22:18 | Wrist camera stale ("camera frame missing or stale") the moment the side camera was added to the game config (`cam_diagonal`), game stockfish9 | All three UVC cameras on USB controller 0000:10:00.0 (bus 1): kernel "Not enough bandwidth for altsetting 11" on 1-2 (wrist). Reproduced: any 3 on bus 1 fail at any side-camera size/fps (1280x720 .. 640x480, 15/30 fps) | Moved cameras between controllers | Fixed by layout (see H3) |
| H2 | 22:28, 22:54 | Servo bus silent ("There is no status packet" from ids 1-6) | Arm power lost: 22:28 after the Ne7 runner miss; 22:54 right after the Bxc3+ elbow stall / collision (likely an overcurrent cut). Adapter `/dev/serial/by-id/usb-1a86_...` stayed present | Jack restored power; `run_logs/tools/reseat_home.py` (slow, `ik_real_long.reseat.json`) | Watch for stalls -> power cuts |
| H3 | 22:39-23:30 | Side camera NexiGo wedged three times on ports of other controllers: 5-2 (enum error -71, then UVC probe -110), 5-1 (descriptor read -110 / address -62), 3-2 ("SET_CUR UVC control ... -110" when the game applied exposure/WB controls; the game hung in `usb_start_wait_urb`) | NexiGo unreliable on the CPU USB controllers (0000:12:00.3/.4); it ran for hours on bus 1 | 23:31 swap: NexiGo back on bus 1 (1-3, with the wrist 1-2), overhead C920 on usb3/3-2. Tested: all three 30 fps, also opened the game's way with colour controls | Fixed by layout; memory `camera-usb-and-gripper-1208.md` |
| H4 | 22:54 | Wrist camera dropped (USB disconnect 1-2), re-enumeration needed 3 tries (-71) at 23:10 | Loose plug at the wrist end (dropped right after the collision) | Jack re-seated it | Check the wrist plug |
| H5 | 23:00-23:12 | Panel's idle grabber left re-plugged cameras in a 30 min / 1 h backoff -> the board-state service ran on the overhead only | Backoff never reset on a new device | Panel agent: backoff resets when a new device appears behind the by-id path; retries 6 s, 30 s, 1 min, 2 min | Fixed (remote-panel/observe.py) |

## Arm moves

| # | Time / log | Move, planner | What happened | Cause | Recovery | Status |
|---|---|---|---|---|---|---|
| M1 | 22:19 stockfish9 | 5...Bb4+, loop then runner fallback | Loop stopped (wrist stale, H1); runner made it in 195 s | H1 | - | done |
| M2 | 22:25 stockfish9 | 6...Ne7, runner (wrist stale) | Runner closed on nothing at g8 (blind grasp); my STOP file then blocked the automatic retry | Runner is blind; STOP file timing | Parked, game restarted | Superseded by M5 |
| M3 | 22:36 stockfish10 | 6...c5, loop | Gripper servo Status 0x20 (overload) during the lift; pre-flight refused the next segment | Jaw held at -7 deg cmd vs -3 deg on the pawn (4 deg squeeze) through a 2.1 s lift; LeRobot gripper limits Overload_Torque 25 %, Protection_Time 2 s | `run_logs/tools/open_jaw_only.py`, park | FIXED: `--jaw-ease-deg 2` (run_real.py: hold 2 deg past the stall; grasp_check vs the eased cmd). Every grasp since: held, no overload |
| M4 | 22:42 stockfish11 | 7...Qc8, runner (d8 rule) | 268 s: plan 28 s + ~3 min clearance search ('every approach tilt', default 4.86 mm < 5 mm target) | Search budget IK_CLEAR_SEARCH_MAX_EVALS 1.5 M (~2 min idle, slower under load) | - | Budget set to 400 k for games (env) |
| M5 | 22:50 stockfish12 | 8...Bxc3+, loop (c3 pick) | `turn_to(... "chosen among the neighbours")` (orient_clear) aborted: tracking error 12.3 deg 0.6 s; LeRobot clamped elbow_flex goals (~-12 -> -6 deg); pieces around c5/d5 knocked over; then servo power lost (H2) | Suspected: long-reach turn near neighbours, elbow can't follow / collision. Under investigation by the fix subagent (Failure 3) | Jack reset the board | Workaround then: ranks 1-3 to the runner (removed 23:46 at Jack's request: closed loop everywhere) |
| M6 | 23:13 stockfish13 | 8...dxc4, loop | Victim (c4 pawn) held; carry to the table refused: "hover mode: TCP z 119 mm below the floor 120 mm at tick 8"; the game's retry went home WITH the pawn and hovered over c4 to pick it again -> e-stopped by me | (a) the carry plan's first ticks climb from the lift height, 1 mm under the executor floor (`run_real.hover_checked`); (b) `play_loop.engine_game` retry restarts `arm_move` from scratch, ignoring a held piece / finished hops | Pawn handed over (10 s jaw open), d5->c4 by `go.sh` (closed loop) | (a) FIXED in the frozen copy 23:55 (`run_logs/cl_src_live`: same plan again with the floor 3 mm lower when nothing moved); (b) fix subagent working on it in yuan-closed-loop/src (not yet in the game) |
| M7 | 23:22 stockfish14 | 9...Ne7, loop then runner fallback | Loop: "the destination leaves no room for a piece held the way it can be taken here (4 orientations...)"; runner did it in 171 s | Loop's grasp-orientation choice vs e7 neighbours | - | Open |
| M8 | 23:25 stockfish14, 23:35 stockfish16 | 10...Kxe7, runner (e8 rule) | Bishop victim removed OK; king grasp closed on nothing, twice. Arm left at grasp height, go home refused ("path starts -7 mm inside a piece") | Runner's grasp lands ~24 mm toward the arm base from the king: read-only `cl.sh check` at the miss pose: TCP board frame FK [19.6, 173.5, 42.2] mm, vision [17.6, 170.6, 44.9] (vision - FK 3.5 mm), e8 centre (21, 147), king measured +0.3/+2.7 mm off centre. So the arm went where the runner planned; the runner's plan for a tall piece next to its base is off | Park with e8 removed from the FEN; Jack made Ke7 | Open: the runner's e8 king grasp plan. Data: `out/kmiss_check/check.json`, runs/20261208_233850 |
| M9 | 23:28 kxe7_hop | Ke8-e7, loop | "no orientation with level jaws reaches the grasp height here" (king grasp 55 mm on e8, next to the base) | `real_world.orient_clear` / `hold_upright`: tilts +-44 deg, joints 4 deg inside range, wrist flex <= 88 deg | - | Twin sweep with wider limits (CL_TILT_MAX_DEG / CL_WRIST_MAX_DEG / CL_MARGIN_DEG env overrides in the frozen copy's real_world.py): out/kdry_*.log |
| M10 | 23:29 stockfish15 | game start | Hung in the kernel on the wedged side camera (H3) | H3 | Killed (SIGTERM) | Fixed by layout |
| M11 | 23:50 stockfish17 | 11...cxd4, loop | Same as M6: victim (d4 pawn) held, carry to the table refused by 1 mm; retry went home with the pawn -> e-stopped | M6 (a)+(b) | Jack took the pawn out (capture done); c5->d4 by `go.sh` with the floor fix | (a) fixed in the frozen copy; (b) open |

## Code state

- The live game runs from a FROZEN copy: `~/Desktop/chess/run_logs/cl_src_live` (launch with `CL_SRC=` that path). It is the code of
  22:59 (jaw ease, `--open-loop` combinable, board-state service wiring, `--robot-moves`) plus, at 23:55, the carry floor fix (M6a)
  and the reach-limit env overrides (M9). `*.frozen_orig` = before those two.
- `~/Desktop/chess/yuan-closed-loop/src/closed_loop` is being edited by the fix subagent (backups `*.pre_retryfix`); the tracing
  subagent adds `trace_spans.py` / `traced_play_loop.py` (per-stage latency and accuracy spans to `run_logs/trace/`).
- Game launch flags: see `out/stockfish17.log` head; since 23:46 `--open-loop none` (closed loop tried on every square, the runner
  only when the loop refuses), `IK_CLEAR_SEARCH_MAX_EVALS=400000`, `--jaw-ease-deg 2`.

## Notes for diagnosis

- 23:49: 11...cxd4 completed with `go.sh c5 d4 cxd4_hop` (frozen copy, closed loop): held at -2.5 deg (eased to -4.9), landed 1.6 mm
  from d4's centre. Game restarted at move 12 as `stockfish18` (`--open-loop none`).
- Latency: EVERY closed-loop run tonight logged `perception on cpu` (stockfish11..18, the go.sh hops): the YOLO looks run on the CPU,
  not the RX 6800 XT (ROCm). See memory `rocm-hide-igpu.md`. A likely large share of the ~80-90 s per closed-loop move.
- Twin reach sweep for the e8 king (M9): `out/kdry_44_88_4.log` and `kdry_60_88_4.log` both refuse (tilt up to 60 deg does not help
  with the wrist <= 88 deg and 4 deg margins); `kdry_60_100_2` / `kdry_80_110_1` pending.

## Board state / game process (23:52-23:58)

| # | Time | What | Cause | Fix |
|---|---|---|---|---|
| B1 | 23:52 | The board service did not accept 12.Qxd4 for minutes; the panel showed the position a move behind | Qxd4 scored 1.0 vs 2.5 for "nothing moved" and the runner-up: margin exactly the 1.5 threshold. The 1.0 was two wooden queens read as kings (c8, d4), 0.5 each | `board_state.py`: a same-colour K<->Q swap costs 0.1 (other wrong types 0.5); service restarted 23:55 (keeps its move list across restarts since 23:58) |
| G1 | 23:49 | Game `stockfish18` died silently right after "perception on cpu" (runs/20261208_234922/events.jsonl ends at "session") | Suspected: the log filter (grep) of the pipeline was tied to the launching shell; when it ended, the game died of SIGPIPE on its next write | `run_logs/tools/run_game.sh NAME FEN` launches the whole pipeline under setsid/nohup and appends "GAME PROCESS EXIT" to the log |
| M12 | 23:59 stockfish19 | 12...Rd8, loop then runner fallback | Loop: "the destination leaves no room for a piece held the way it can be taken here (8 orientations: the arm cannot hold their tilt there)"; the runner makes h8d8 | Near-base limit of the loop (rank 8, next to the arm's base): the grasp tilts that reach h8 cannot be held at d8. Same family as M7 (Ne7) and M9 (Ke8) | - | Open: reach sweep (CL_TILT_MAX_DEG / CL_WRIST_MAX_DEG / CL_MARGIN_DEG) |

## Fixes adopted at the next person's move (switch_at_wait.sh: stockfish19 -> stockfish20, code run_logs/cl_src_next)

- Fix subagent (M6/M11): the carry is planned from the last command, not the drooped measured joints (the 1 mm floor refusal came from a
  start 12 mm low, elbow 2.2 deg short with the pawn in the jaw), plus a floor-margin pre-check that lifts first; a stopped hop with the
  piece in the jaw is carried on in place (no trip home, no re-pick); finished hops are not redone; hand-over only on the third stop.
  Twin evidence in the subagent's scratchpad out/ (f1_*, f2_*). Bxc3 (M5) cause: turn_to replans each step from the sagging measured
  joints at long reach (96 -> 56 mm), the elbow lags > 6 deg, LeRobot clamps it, stall. Not fixed yet.
- Reach (M9/M12): twin kdry_60_100_2 completes Ke8-e7 with CL_WRIST_MAX_DEG=100 CL_MARGIN_DEG=2 (wrist 90 deg at the hover, 79 at the
  grasp, tilt -16); run_game.sh exports CL_TILT_MAX_DEG=60 CL_WRIST_MAX_DEG=100 CL_MARGIN_DEG=2 from stockfish20 on.
| M13 | 00:0x stockfish19 | 12...Rd8, runner (loop refused, M12) | Runner closed on nothing on the h8 rook (jaw -6.6 vs planned -6.2); arm left low at h8, go home refused | Runner's blind grasp on rank 8 next to the base (same family as M8) | Jack made Rd8 by hand; arm parked; service caught Rd8 and 13.Qh4+ once the arm cleared | Jack: "the core problem here is that Yuan's planner doesn't try to go for the back rank. I will try to fix this later." Lead: the loop's wrist-flex cap 88 deg (real_world.orient_clear / hold_upright); twin needs 90 at e8 |

From 13...(Black in check after 13.Qh4+): game `stockfish20` on run_logs/cl_src_next (fix subagent's play_loop.py + run_real.py, widened
reach env), launched with run_logs/tools/run_game.sh.
| M14 | 00:1x stockfish20 | 14...Ke8 (d7->e8), loop then runner | With the widened reach (CL_TILT_MAX_DEG 60, CL_WRIST_MAX_DEG 100, CL_MARGIN_DEG 2) the loop still refused: "the destination leaves no room for a piece held the way it can be taken here (15 orientations: the arm cannot hold their tilt there)"; the runner makes d7e8 | The PLACE side on rank 8: none of the 15 grasp orientations at d7 can be held at e8. The twin's e8->e7 success (kdry_60_100_2) was the pick side only. For Jack's back-rank fix: real_world.place_options / orient_clear "later" candidates | - | Open (Jack: will fix the back rank) |
Also 13...Kd7 (e7->d7): loop, 84.3 s (stockfish20). 14.Rad1+ read in 5 s.
| M15 | 00:0x stockfish20 + runner_move.py | 14...Ke8 (d7->e8), runner x2 | 1st: closed on nothing (jaw -4.5 vs -3.9), Jack: "the grip was to the right by like 4mm". 2nd (run_logs/tools/runner_move.py, config ik_real_long.kinglow.json: setup.grasp_h_frac king 0.62 = 45.3 mm instead of the 55 mm profile band, grasp target 4 mm toward the a-file: d7 [26.8, 362.0] -> [30.8, 361.6] mm scene): closed on nothing again (jaw -4.9 vs -4.4) | Runner's king grasp unsolved: 4 of 4 king grasps by the runner missed tonight (e8 x2, d7 x2); the closed loop held the same king (Kd7, 2.7 deg). Suspects: the runner's real jaw closes 3.8-4.5 deg past the twin's hold (REPORT_1208 table), its grasp point model vs the closed loop's GBIAS (0,0,-8.5 mm), the wooden king's shape vs its profile | Arm parked; game paused for the night at 14...? (Black to move) | Open |

PAUSED 2026-12-09 ~00:10 at rnqr4/pb1k1ppp/1p2p3/4P3/1bB4Q/2N2N2/PP3PPP/3R1RK1 b - - 4 14 (Black to move; Stockfish wants Ke8).
