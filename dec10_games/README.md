# Dec 10 2026: text logs of the real long-arm chess games (for the paper)

Text only. No images, no video, no model weights. The videos are in the private
`andrewboldi/chess-bot-videos` release `videos-20261210`; each `runs/*/VIDEOS_OFFLOADED.txt`
holds the download command and sha256 of that run's videos. Setup, flags and code tags
are in `src/closed_loop/rig/DEC10_RUNS.md`.

Setup in one line: the person played White on the board, the long arm played Black
(Stockfish 19 at Elo 1500, 1 s a move). The overhead camera read the person's moves
(nobody typed). Times are PST, 2026-12-10.

## The two games

One game spans several runs: a run that stops (stop file, crash, or a move the arm could
not make) is relaunched from the position reached (`--fen`).

- **Game 1** = `game1210b` ... `game1210j`, from 1.Nf3 (arm: ...c5). It ends in `game1210j`
  with 11...Qxh2# by the arm (`GAME OVER: 0-1 (checkmate)`). Qxh2# first failed in
  `game1210g`, `h` and `i` (floor and offset limits stopped the loop before the grasp; the
  run paused for a hand move and was relaunched), then was played by the arm in `j` with
  `CL_NO_FLOOR=1`.
- **Game 2** = `game1210k` ... `game1210r`, from the start position. Last run `game1210r`
  (09:51); the person ended the game at about 09:52. The arm could not make Bxd1
  (`q`: trajectory rejected by the hover floor, 6 tries; `r`: servo read error
  "no status packet"), so Game 2 has no result.

Note: issue 439's wording was "game 2 = c..r"; by the FEN chain, `c`..`j` continue game 1
(`k` restarts from the initial position), so this README groups them as above.

## Runs

"Robot moves" are the arm's moves finished by the closed loop (from the `PLY n SAN: loop in`
lines); "person moves" are White's moves the camera confirmed (`yours, seen on the board`).
Counts per run are also in each log's final `GAME:` line.

| run | start (PST) | runner dir under `runs/` | start FEN | robot moves done by the loop | person moves seen | how the run ended |
|---|---|---|---|---|---|---|
| `game1210b` | 07:16 | `20261210_071600` | `rnbqkbnr/pppppppp/8/8/8/5N2/PPPPPPPP/RNBQKB1R b KQkq - 1 1` | - | - | ended without a result or stop file (killed or relaunched) |
| `game1210c` | 07:33 | `20261210_073301` | `rnbqkbnr/pppppppp/8/8/8/5N2/PPPPPPPP/RNBQKB1R b KQkq - 1 1` | c5 | - | stopped by the person (stop file) |
| `game1210d` | 07:37 | `20261210_073730` | `rnbqkbnr/pp1ppppp/8/2p5/8/5N2/PPPPPPPP/RNBQKB1R w KQkq - 0 2` | Nf6, Nc6, Ne4, Qa5 | d4, dxc5, Bg5, Nbd2 | stopped by the person (stop file) |
| `game1210e` | 07:48 | `20261210_074828` | `r1b1kb1r/pp1ppppp/2n5/q1P3B1/4n3/5N2/PPPNPPPP/R2QKB1R w KQkq - 5 6` | d5, Nxg5 | e3, Bd3 | ended without a result or stop file (killed or relaunched) |
| `game1210f` | 07:54 | `20261210_075421` | `r1b1kb1r/pp2pppp/2n5/q1Pp2N1/8/3BP3/PPPN1PPP/R2QK2R b KQkq - 0 8` | h6 | - | ended without a result or stop file (killed or relaunched) |
| `game1210g` | 07:57 | `20261210_075721` | `r1b1kb1r/pp2ppp1/2n4p/q1Pp2N1/8/3BP3/PPPN1PPP/R2QK2R w KQkq - 0 9` | hxg5, Qc7 | O-O, Nb3, Nd4 | the arm did not make Qxh2#; the run paused for a hand move and was relaunched |
| `game1210h` | 08:12 | `20261210_081153` | `r1b1kb1r/ppq1ppp1/2n5/2Pp2p1/3N4/3BP3/PPP2PPP/R2Q1RK1 b kq - 3 11` | - | - | the arm did not make Qxh2#; the run paused for a hand move and was relaunched |
| `game1210i` | 08:15 | `20261210_081450` | `r1b1kb1r/ppq1ppp1/2n5/2Pp2p1/3N4/3BP3/PPP2PPP/R2Q1RK1 b kq - 3 11` | - | - | the arm did not make Qxh2#; the run paused for a hand move and was relaunched |
| `game1210j` | 08:19 | `20261210_081914` | `r1b1kb1r/ppq1ppp1/2n5/2Pp2p1/3N4/3BP3/PPP2PP1/R2Q1RK1 b kq - 3 11` | Qh2# | - | 0-1 (checkmate) |
| `game1210k` | 08:43 | `20261210_084309` | `start position` | c5, Nc6, Nf6, Na5, g6, a6, d6, exf6 | Nf3, c4, g3, Bg2, d3, O-O, Bg5, Bxf6 | stopped by the person (stop file) |
| `game1210l` | 08:56 | `20261210_085633` | `r1bqkb1r/1p3p1p/p2p1pp1/n1p5/2P5/3P1NP1/PP2PPBP/RN1Q1RK1 w kq - 0 9` | Bd7, Bh6 | Qa4+, Qc2, Nc3 | the arm did not make Rb8; the run paused for a hand move and was relaunched |
| `game1210m` | 09:05 | `20261210_090523` | `r2qk2r/1p1b1p1p/p2p1ppb/n1p5/2P5/2NP1NP1/PPQ1PPBP/R4RK1 b kq - 5 11` | - | - | the arm did not make Rb8; the run paused for a hand move and was relaunched |
| `game1210n` | 09:09 | `20261210_090929` | `r2qk2r/1p1b1p1p/p2p1ppb/n1p5/2P5/2NP1NP1/PPQ1PPBP/R4RK1 b kq - 5 11` | Rb8, b6, O-O | e4, Nd5 | ended without a result or stop file (killed or relaunched) |
| `game1210o` | 09:22 | `20261210_092230` | `1r1q1rk1/3b1p1p/pp1p1ppb/n1pN4/2P1P3/3P1NP1/PPQ2PBP/R4RK1 w - - 2 14` | Bg7, Nb7, Re8, bxc5, Nxc5 | a3, b4, d4, bxc5, dxc5, Nxf6+ | the arm did not make Bxf6; the run paused for a hand move and was relaunched |
| `game1210p` | 09:42 | `20261210_094207` | `1r1qr1k1/3b1pbp/p2p1pp1/2nN4/2P1P3/P4NP1/2Q2PBP/3R1RK1 b - - 1 19` | Ba4 | - | stopped by the person (stop file) |
| `game1210q` | 09:47 | `20261210_094737` | `1r1qr1k1/5pbp/p2p1pp1/2nN4/b1P1P3/P4NP1/5PBP/2QR1RK1 b - - 3 20` | - | - | the arm did not make Bxd1; the run paused for a hand move and was relaunched |
| `game1210r` | 09:51 | `20261210_095133` | `1r1qr1k1/5pbp/p2p1pp1/2nN4/b1P1P3/P4NP1/5PBP/2QR1RK1 b - - 3 20` | - | - | the arm did not make Bxd1; the run paused for a hand move and was relaunched |

Also in `logs/out/`: `game1210.log` (a launch that stopped at once: "Try running
`lerobot-find-port`", no arm connected, no run folder) and `game1210b` (only `run_meta.json`;
its log shows the first Nc6 plan then ends).

Runner dirs `runs/20261210_063225`, `064026`, `065207`, `065713` (06:32 to 06:57) are earlier
test runs of the same morning with no game log; they are included because they are Dec 10 runs.

## Files

| path | what it holds |
|---|---|
| `logs/out/game1210<x>.log` | the run's console log: Stockfish moves (`ENGINE plays SAN (uci)`), timings (`loop in N s`), failures, `GAME:` summary |
| `logs/out/game1210<x>/run_meta.json` | the command line, arguments, start time and md5s of the code files |
| `logs/out/game1210<x>/play_loop.json` | the game state the loop wrote (title, FEN, move rows, captures) |
| `logs/out/game1210<x>/looks.jsonl` | every camera look: board-pose fit, frames used, per-look numbers (image file names only, images not included) |
| `logs/out/game1210<x>/loop_log_NNN_<uci>.json` | the closed loop's per-move log (steps, looks, corrections) |
| `runs/20261210_HHMMSS/events.jsonl` | the runner's plans, clearances, grasp heights, phases |
| `runs/20261210_HHMMSS/joints.jsonl[.gz]` | every streamed tick: command, measured, sent, load, torque, status, temperature. Files over 5 MB are gzipped (`.jsonl.gz`) |
| `runs/20261210_HHMMSS/VIDEOS_OFFLOADED.txt` | where that run's three videos are (private release) |
| `run_logs/board_state/service_1210.log` | the board reader's log for Dec 10 (see below) |
| `run_logs/board_state/state.json` | the board reader's last state, written 10:24: `"ok": false, "why": "no fresh frames"` (readers were already stopped) |

## How these were produced

Copied from the laptop, read-only, by a script that parses each JSON/JSONL file, applies the
scrub below, and writes it back (JSON re-serialised, JSONL one compact object per line). Sources:
`~/Desktop/chess/yuan-closed-loop/out/game1210*` (logs plus `run_meta.json`, `play_loop.json`,
`looks.jsonl`, `loop_log*.json`), `~/Desktop/chess/run_logs/board_state/`
(`service_1210.log`, `state.json`), `~/Desktop/chess/chess-bot-long-arm/runs/20261210_*/`.

## Not included

- `*.jpg` frames in `out/game1210*/` (1832 images) and all videos: images and video.
- `run_logs/trace/*game1210*.jsonl`: **there is no `run_logs/trace/` folder on the laptop** and
  no trace file mentions `game1210`, so these runs were not traced (or the traces were not kept).
- `run_logs/board_state/service.log`: the file is named `service_1210.log` here, and it holds
  only one line (07:34 `MOVE c5`) plus an earlier traceback (`ultralytics` not importable).
  `service_1209.log` is empty and not included. `state.json` is from 10:24 Dec 10 (end of the day).
- `board_state.py`, `side_reader.py`, `board_state_service.py`, `__pycache__`, `state.tmp`.

## Scrub

Removed or replaced by `[REDACTED]`: API keys (sk-, ghp_/gho_/github_pat_, AIza, xox), JWT-like
`eyJ...`, Bearer tokens, `key/token/secret/password/auth*` fields and `name=value` pairs, email
addresses, `data:` URIs and any base64-looking string of 120+ characters. Local paths were kept.
Result on these files: 0 matches in every class before and after scrubbing, so nothing had to
be redacted; the content equals the sources apart from JSON formatting.
Scan after scrubbing (regexes for all of the above plus a Shannon-entropy check on 32+ character
tokens): all counts 0.
