# Dec 10 2026: the closed-loop games on the real long arm (launch record)

The first good runs of the closed loop on the real long arm. The person played
White on the board and the arm played Black (Stockfish at Elo 1500, 1 s per move).

- **Game 1** ended with 11... Qxh2# by the arm. The run that played it is
  `game1210j` (started 08:19 PST; `GAME OVER: 0-1 (checkmate)`).
- **Game 2** ran until about 09:52 PST. Its last run is `game1210r` (09:51 PST).
  The person ended it.

Relaunches within a game start from the position reached (`--fen`), so one
game spans several runs (`game1210c` ... `game1210r`).

## Code: tags

| run | closed loop (`src/closed_loop`) | rig checkout (`ik_chess`, `src/robot`, `calib`, configs, board reader) |
|---|---|---|
| `game1210j` (game 1, Qxh2#) | `dec10-game1-mate` | `dec10-game1-mate-rig` |
| `game1210r` (game 2, last run) | `dec10-last-run` | `dec10-last-run-rig` |

The md5s of `play_loop.py`, `real_world.py`, `run_real.py`, `controller.py`
and `perceive.py` at those tags equal the `code_md5` that each run wrote to
`out/<run>/run_meta.json`:

| file | game1210j | game1210r |
|---|---|---|
| play_loop.py | 72aaa615 | f076d911 |
| real_world.py | 9796abae | 7737b4b1 |
| run_real.py | ce3a3742 | 24a86ebf |
| controller.py | 5388bd97 | 5388bd97 |
| perceive.py | 41fdb655 | 41fdb655 |

After the last run, at 10:22 PST, there is one more change: a stop file older
than the launch is a leftover (`CL_LAUNCH_T`). It has not run on the arm yet.

## How it was started

The code came from two checkouts.

- **Closed loop:** `src/closed_loop` of the closed-loop branch, reached through
  `~/Desktop/chess/yuan-closed-loop/src` (a symlink). The launcher was `cl.sh`
  in that folder; it is identical to `rig/cl.sh` here.
- **Everything else:** `~/Desktop/chess/chess-bot-long-arm`, the rig checkout.
  `cl.sh` changes to that folder, and `run_real.py` puts `./ik_chess` and
  `./src/robot` on `sys.path`. So `ik_chess`, `src/robot`, `calib/` and the
  config `night_1208/run_logs/configs/ik_real_long.game.json` all came from
  the rig checkout.

Python was `~/Desktop/chess/chess-bot-ik-real/.venv` (3.12.11, mujoco 3.12.0,
numpy 2.2.6, opencv 4.13.0), with `PYTHONPATH=.yolo_pkgs` (ultralytics
8.4.231, gitignored).

Both runs used two tmux windows:

1. **Board reader** (window `BOARD`). It ran from a copy of
   `night_1208/run_logs/board_state` at `~/Desktop/chess/run_logs/board_state`.
   In the copy, `/home/jack` is replaced by `/home/andrew` in `board_state.py`
   and `side_reader.py`. `board_state_service.py` is as at the rig tags.

   ```
   cd ~/Desktop/chess/run_logs/board_state && CUDA_VISIBLE_DEVICES='' \
     PYTHONPATH=$HOME/Desktop/chess/chess-bot-long-arm/.yolo_pkgs BS_MARGIN=1.0 \
     ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python -u board_state_service.py --fen "$FEN"
   ```

2. **Game** (window `ROBOT`). `run_game.sh` is in this folder; at each tag it
   is the version that run used.

   ```
   # game1210j (game 1; --robot-moves c7h2 makes the arm's first move Qxh2#)
   CL_NO_FLOOR=1 CL_SVC_MARGIN=1.0 run_game.sh game1210j \
     "r1b1kb1r/ppq1ppp1/2n5/2Pp2p1/3N4/3BP3/PPP2PP1/R2Q1RK1 b kq - 3 11" --robot-moves c7h2

   # game1210r (game 2, last run)
   CL_MIKE=1 CL_NO_FLOOR=1 CL_BLIND_OK=1 CL_SVC_MARGIN=1.0 run_game.sh game1210r \
     "1r1qr1k1/5pbp/p2p1pp1/2nN4/b1P1P3/P4NP1/5PBP/2QR1RK1 b - - 3 20"
   ```

   `CL_MAX_TRIES` was not set; it defaults to 10. During `game1210j`, one
   board camera (`/dev/video2`) was put on auto exposure and white balance by
   hand with `v4l2-ctl` (08:20 PST). `run_game.sh` has done that itself since
   08:28 (`CAM_AUTO`).

3. **Mike**, the voice (`CL_MIKE=1`, `game1210r` only). This is berkeley-mike's
   server, a separate repository and not part of this one.
   `src/closed_loop/mike_api.py` is the client.

## The flags

The defaults are unchanged: without these flags the floors and the
board-pose requirement stay on.

| flag | what it does | why (12-10) |
|---|---|---|
| `CL_NO_FLOOR=1` | no TCP floor and no 4 mm board floor in the loop. In `game1210r`'s code it also drops the runner's hover floor | the 4 mm floor stopped Qxh2# (target 2.4 mm above the board at h2), and the hover floor refused the d1 hover on a sub-mm dip. User: "Drop safety constraints." |
| `CL_BLIND_OK=1` | when no board pose is measured, go on with the loop's own estimate | the a8 rook's hover looks found no board pose three times |
| `CL_SVC_MARGIN=1.0` | board-state margin for confirming moves (default 1.5) | one side-camera reading gave d2d4 a margin of 1.44, and the game waited forever |
| `BS_MARGIN=1.0` | the board reader's margin (default 1.5) | only the overhead camera reads the board |
| `CL_MAX_TRIES` | retries for a failed move (default 10) | every failed move is retried automatically |
| `CL_MIKE=1`, `CL_MIKE_PORT` | moves and arm status go to Mike | Mike is the only voice |
| `CL_LAUNCH_T` | set by `run_game.sh`; a stop file older than this is a leftover | `game1210r` deleted the user's "end the game" stop file |

## Not in git

Model weights are gitignored (`*.pt`) and come from this repo's releases:

| file under `weights/` | release | sha256 |
|---|---|---|
| `piecepose-v2-set42/pose_v2_set42.pt` (`--pose_weights`, board reader) | `piecepose-v2-set42` | f6adbbf3b209b227d587d4d28392a120200216252f1df9826bf30aea22371878 |
| `board-corners-v1/board_corners_v1.pt` (`--corner_ckpt` default) | `board-corners-v1` | a14d4795f6fef4141f4ea2ffb4d74f212c75ffec5b02842d0231ffa48e4aa839 |

The camera images and videos of the runs are not in git either. The videos go
to the private video releases (`video_offload.py`).
