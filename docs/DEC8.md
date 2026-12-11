# 2026-12-08 evening: Jack vs Stockfish on the long arm (paused 12-09 ~00:10)

Jack plays White by hand; the arm plays Black with Stockfish 16 (Elo 1500, 1 s). Nobody types: the board comes from a continuous
board-state service (overhead + side camera, fused), the arm moves through Yuan's wrist closed loop (fallback: the runner's
open-loop planner).

Game so far: 1.e4 e6 2.d4 d5 3.e5 b6 4.Nf3 Bb7 5.c4 Bb4+ 6.Nc3 c5 7.Bg5 Qc8 8.Bd3 dxc4 9.Bxc4 Ne7 10.Bxe7 Kxe7 11.O-O cxd4
12.Qxd4 Rd8 13.Qh4+ Kd7 14.Rad1+ (Black to move, Stockfish wants Ke8). Paused at
`rnqr4/pb1k1ppp/1p2p3/4P3/1bB4Q/2N2N2/PP3PPP/3R1RK1 b - - 4 14`.

## Read first

- `night_1208/docs/INCIDENTS_1208.md`: every failure of the night (hardware H1-H5, arm moves M1-M15, board state B1, game G1) with
  cause, recovery, fix status and the logs to look at.
- `night_1208/docs/REPORT_1208.md`: where the seconds and millimetres go (tracing subagent, from tonight's logs + runner runs).

## What is in `night_1208/`

| Folder | What |
|---|---|
| `yuan_closed_loop_src/` | The closed-loop code the game ran last (`run_logs/cl_src_next` on the robot PC): Yuan's `src/` at 67366e1b + tonight's changes: `--jaw-ease-deg` (gripper overload), `--engine` game wiring to the board-state service (`--board-state`, `--robot-moves`, `--open-loop auto,SQ..`/`none`), the fix subagent's held-piece resume + table-carry planning from the command (`run_real.py`, `play_loop.py`), reach-limit env overrides `CL_TILT_MAX_DEG` / `CL_WRIST_MAX_DEG` / `CL_MARGIN_DEG` (`real_world.py`), the tracer `trace_spans.py` + `traced_play_loop.py` |
| `yuan_closed_loop_root/` | The launchers next to it (`cl.sh`, `game.sh`, `go.sh`, ...) |
| `run_logs/board_state/` | `board_state.py` (lattice grid + PiecePose per camera, orientation by rotation, fusion, K/Q swap cheap) and `board_state_service.py` (state.json every ~2.5 s) |
| `run_logs/tools/` | `run_game.sh` (detached game launch, traced by default), `switch_at_wait.sh`, `park_now.py`, `reseat_home.py`, `open_jaw_only.py`, `runner_move.py` (runner move with a corrected grasp target) |
| `run_logs/configs/` | `ik_real_long.game.json` (all three cameras), `.reseat.json`, `.kinglow.json` (king grasp 0.62 h) |
| `run_logs/trace/` | twin trace runs (jsonl) and the report |
| `run_logs/recovered_1208/` | `board_fit.py`, `mount_looks.py`, `mount_fit.py`, `sag_refit.py` rebuilt from the session history (the originals were in /tmp, lost in the power cut) + `RUNS_AND_OUTPUTS.txt` (the recorded mount fit: 13 looks, mount change [1.1, 11.9, 3.0] mm, 3.64 deg, spread 11.9 mm rms) |
| `remote_panel/` | chess-1d1b6 Observe tab: live cameras, board state card, Stockfish 2500 eval toggle, Pipeline (state machine + latency/accuracy) card; `observe.py` service |
| `logs/out/` | Every game / hop / twin log of 12-08 (text) + per-run json/jsonl (looks, play_loop.json, check.json). No images. |

## Rig facts learned tonight

- Cameras: never three on USB controller 0000:10:00.0 (bandwidth). Since 23:31: NexiGo side on 1-3 (with the wrist on 1-2), C920
  overhead on usb3/3-2. The NexiGo wedged on every port of the CPU controllers (5-2, 5-1, 3-2).
- Gripper (ID 6) has LeRobot's limits Overload_Torque 25 % / 2 s: hold a piece 2 deg past where it stops the jaw (`--jaw-ease-deg 2`).
- Perception ran on the CPU in every closed-loop run tonight (`perception on cpu`).
- The closed loop cannot do most back-rank moves next to the base: pick e8 needs wrist flex 90 deg (its cap was 88; twin succeeds
  with `CL_WRIST_MAX_DEG=100 CL_MARGIN_DEG=2`), places on d8/e8 still refused ("the arm cannot hold their tilt there"). Jack: "the core
  problem here is that Yuan's planner doesn't try to go for the back rank. I will try to fix this later."
- The runner's king grasp missed 4 of 4 (e8, d7; also with 45 mm grasp height and a 4 mm target shift); the closed loop held the same king.
