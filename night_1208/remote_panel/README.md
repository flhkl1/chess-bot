# Chess robot remote panel

A web page where a few invited Google accounts can start, watch and stop the long-arm robot on this PC.

```
browser ──Google sign-in──▶ Firebase (Hosting + Auth + Firestore) ◀──outbound only── agent.py on the robot PC
```

- **Nothing on the robot PC listens on a port.** `agent.py` connects out to Firestore and picks up commands.
- **Only emails in `access/allowlist`** (a Firestore document) can read the robot's status or send a command
  (`firestore.rules`). Sign-in is Google only.
- **The agent runs only the jobs in `job_argv`** (self-play a recorded game, play Stockfish, self-check), with
  checked parameters, never through a shell. A command older than 30 s is refused, so a "start" queued while the PC
  was offline never moves the arm later.
- **Stop** sends Ctrl-C to the run (its e-stop), then SIGTERM after 10 s and SIGKILL after 20 s.
- **One arm user at a time:** real-arm jobs take the same lock as `scripts/long_arm/ik.sh`, and the agent refuses to
  start one while a robot program started on the PC itself is running.

**Terminal tab:** a shell on this PC (as `jack`) for the same allowed people. `shell.py` answers a WebRTC offer the page
writes to `shells/{id}`, after checking the person's Firebase ID token itself (Google sign-in, verified email, on the
allowlist, same email as the request); keystrokes and output then go browser <-> PC directly, encrypted. With tmux
installed, each person gets a tmux session (`tmux -L web`, `web-<name>`): closing the tab leaves programs running and
Connect reattaches. On a network that blocks direct connections, set `CHESSBOT_ICE` to add a TURN relay (see `shell.py`).

**chessbot (another computer, Linux or macOS):** `web/chessbot.py`, served at `/chessbot.py`. `chessbot login` prints a
link to `cli.html`; an allowed person signs in with Google there and confirms, and the sign-in comes back through
`cli_logins/{id}` encrypted with a key that only the CLI and the link's #fragment hold. Then `chessbot run 'CMD'`,
`put`, `get` and `attach` use the same handshake and checks as the Terminal tab (`shell.py`: run / put / get / shell modes).
`agent.py revoke EMAIL` signs a person out everywhere.

**SSH (home network only):** `chessbot-ssh.service` runs Ubuntu's own sshd, unpacked into `~/.local/opt/openssh` and
run as jack (no root), on port 2222 with `sshd_config`: keys only, logins only from 10.0.0.0/24. Each key in
`~/.config/chessbot-ssh/authorized_keys` carries its owner's email (`ssh_keys.sh add EMAIL 'KEY'`), so SSH sessions and
what they start show in the Activity tab. Connect: `ssh -4 -p 2222 jack@jack-MS-7D75.local` (or `jack@10.0.0.121`).

**Observe tab:** what the robot is doing right now, read-only. `observe.py` (`chessbot-observe.service`, nice 10, 20 % CPU cap)
watches the robot programs (`play_loop.py` / `run_real.py` = Yuan's wrist closed loop, `rig_pnp.py` / `play_game.py` = the slow
open-loop planner, `rig_pnp_fast.py` / `selfplay.py` / `run.py` = the fast mover) and the files they already write: the live
program's log (its stdout file or `tee` target, else the newest run log in `~/Desktop/chess/run_logs`, `yuan-closed-loop/out`,
the Claude scratchpads: `OBSERVE_LOG_DIRS`), the runner's recording (`joints.jsonl`: motion phase and servo temperatures;
`verify_*_overhead.jpg`, `reads/*.jpg`), the loop's `looks.jsonl` and wrist frames, and `/proc/locks` for the arm lock. It never
opens the serial port or takes the arm lock; it opens the cameras only for idle grabs (below). It writes `observe/current` (state, planner, the move's stages, board, temperatures,
lock), `observe/history` (moves, events), `observe/log` (log tail) and `observe/frame_{wrist,overhead,side}` (480 px JPEGs of
the newest saved frames) and `observe/live` (live cameras, below).

**Live cameras** (`observe/live`, the Observe tab's camera tiles): every robot program opens its cameras through the runner's
`ik_chess/real/cameras.py`, which now writes each camera's newest frame about once a second to `~/Desktop/chess/run_logs/live/`:
`<cam>.jpg` (640 px, the tile), `<cam>_full.jpg` (full size, undistorted exactly like `CvCamera.latest()` serves it, JPEG q95)
and `<cam>.json` (capture time `t`, size, `src` run/idle), each replaced atomically, on a background thread that never raises
into the camera path. When no robot program runs, `observe.py`'s idle grabber writes the same files: every ~3 s it takes
`$XDG_RUNTIME_DIR/chess_cameras.lock` exclusively without waiting (cameras.py holds it shared while any camera is open), opens all
cameras with the rig's colour settings, keeps one frame, closes them and lets go (~1-1.5 s); a program that starts meanwhile
touches `chess_cameras.want` and the grab lets go at once (cameras.py waits at most 5 s for the lock, then opens anyway). A camera
that fails or hangs is retried after 6 s, 30 s, 1 min, then every 2 min, and at once when it is re-plugged (a new device behind
its `/dev/v4l/by-id` path); an unplugged camera is not tried. Idle grabs run only while someone has the Observe tab open
(the page writes `observe_watch/{uid}` every 40 s) or a consumer touches `run_logs/live/REQUEST` at least once a minute, and
never while the arm lock is held or a robot process is up. `observe/live` (all cameras in one document, ~30 KB each) goes out
only while someone watches: at most every 2 s when a camera changed visibly, else every 15 s; it counts against the same
write budget (about 1800 writes an hour at most while watched during a run).

**Board state** (`observe/board`, the Observe tab's Board state card): the board-state service writes
`~/Desktop/chess/run_logs/board_state/state.json` every ~2.5 s (tracked FEN, the moves it saw, the fused read and each camera's
read with confidences, frame ages). `observe.py` publishes it only while someone watches and only when its read counter moved:
every 2.5 s when the position or a read letter changed, else every 7.5 s. The card draws the fused read (red: the cameras
disagree; dashed: not the tracked position), the tracked FEN and last moves, each camera's read as a small board with its frame
age, and a stale warning when the last read is older than 15 s.

**Stockfish 2500** (`observe/eval`, the switch at the top of the Board state card, default off): the switch writes
`observe/controls {stockfish_eval}` (allowlist only). While it is on, `observe.py` keeps one `sf_eval.py` helper open
(`nice -n 15`, the chess-bot-ik-real venv's python-chess, Stockfish 16 from chess-bot/third_party, Threads 1, Hash 32,
UCI_LimitStrength + UCI_Elo 2500) and asks it for one ~1 s search per new tracked FEN while someone watches (once when switched on,
then at each change; never again on the same position). The card shows the evaluation of the engine's top line (White's view,
mate as M#), its depth and a 5-move line in SAN, the move the 2500-Elo engine picks from that search, the FEN and its age. Off
stops the helper and its engine. The helper runs inside the service's CPU cap (20 %), so a search gets about a fifth of a core. Writes go out only on a change, throttled per document (about 0.5/s in a busy run,
none when idle but a heartbeat every 2 min) and counted per day: past 9000 they slow 4x, past 14000 only a slow heartbeat goes out,
so the panel's free daily Firestore writes stay for the Robot and Terminal tabs (`OBSERVE_WRITE_BUDGET=soft,hard` to change).
The page (`web/observe.js`, `web/observe.css`) listens only while the tab is open and the browser tab is visible.
`observe.py parse LOG` prints what it makes of a log, offline.

**Pipeline** (`observe/trace`, the Observe tab's Pipeline card, `web/pipeline.js`): per-stage latency and accuracy of a game started
with `CL_MAIN=traced_play_loop.py` (yuan-closed-loop `src/closed_loop/traced_play_loop.py` + `trace_spans.py`: the same play_loop.py
run under runpy, its functions and the runner's wrapped by name, spans to `~/Desktop/chess/run_logs/trace/<time>_<out>.jsonl`).
`trace_view.py` reads the newest trace (the live robot process's own when it has one) and splits every move's time EXCLUSIVELY by
state (each second once, for the innermost span: engine, arm move, the closed loop's leave home .. post-release look, the open loop's
go home first / leave home / plan / execute / verify, go home, board-state confirm, person's move) and kind (planning, arm motion,
looks, checks, engine, waiting). The card draws the state machine with the live state, each state's time and share of the move, a
waterfall of the move, latency and accuracy tables per move, and per state its calculations (IK solves / converged / residuals,
hot calls such as clearance checks and twin simulation, plan attempts, placement retries, the clearance search, TOPP and the speed
cap, each stream's planned vs actual time and tracking error, each look's frame / net / fit times and errors, jaw readings, grasp
checks). Written only while someone watches, at most every 5 s when new spans arrived (x4 past the soft budget), never past the hard
one. `python3 trace_view.py [TRACE]` prints the document offline.

| File | What |
|---|---|
| `agent.py` | the agent (a systemd user service: `chessbot-remote.service`) |
| `observe.py`, `web/observe.js`, `web/observe.css` | the Observe tab (`chessbot-observe.service`) |
| `trace_view.py`, `web/pipeline.js` | the Observe tab's Pipeline card (a traced game's spans, `observe/trace`) |
| `sshd_config`, `ssh_keys.sh` | SSH on the home network (`chessbot-ssh.service`) |
| `web/chessbot.py`, `web/cli.html` | the command for other computers, and its sign-in page |
| `shell.py`, `tmux-web.conf` | the terminal service (`chessbot-shell.service`) |
| `web/index.html` | the panel (served by Firebase Hosting) |
| `firestore.rules` | who may read and write what |
| `firebase.json`, `.firebaserc` | deploy config (`firebase deploy` from this folder) |

Credentials: the agent reads the service-account key at `~/.config/chessbot-remote/service-account.json`
(mode 600, never commit it). It runs the robot code from `~/Desktop/chess/chess-bot-long-arm`
(`CHESSBOT_REPO` to change).

## Everyday

```bash
.venv/bin/python agent.py allow                                  # who is allowed
.venv/bin/python agent.py allow a@berkeley.edu b@gmail.com       # replace the list (lowercase emails)
systemctl --user status chessbot-remote                          # is the agent up
journalctl --user -u chessbot-remote -f                          # its log
systemctl --user restart chessbot-remote                         # after editing agent.py
systemctl --user restart chessbot-shell                          # after editing shell.py (tmux sessions survive)
systemctl --user restart chessbot-observe                        # after editing observe.py (safe any time: it only watches)
journalctl --user -u chessbot-observe -f                         # its log (writes per 5 min)
.venv/bin/python observe.py parse ~/Desktop/chess/run_logs/X.log # what the Observe tab makes of a log
.venv/bin/python observe.py grab                                 # one idle grab now (refused while a robot program runs)
journalctl --user -u chessbot-shell                              # who opened a shell, when, for how long
tmux -L web ls                                                   # the web tmux sessions; attach with tmux -L web a -t web-<name>
~/.local/bin/firebase deploy                                     # after editing web/ or firestore.rules
```

## Setup from scratch

1. Firebase console: create a project; Authentication → Google sign-in on; Firestore (production mode);
   add a Web app with "Also set up Firebase Hosting"; Project settings → Service accounts → Generate new private key.
2. Key: `install -Dm600 <downloaded>.json ~/.config/chessbot-remote/service-account.json`
3. `uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python firebase-admin opencv-python-headless`
4. `firebase login`, then `firebase use --add <project-id>` and `firebase deploy`.
5. `.venv/bin/python agent.py allow <emails...>`
6. `ln -sf $PWD/chessbot-remote.service ~/.config/systemd/user/ && systemctl --user daemon-reload && systemctl --user enable --now chessbot-remote`
   and `loginctl enable-linger $USER` so it runs with nobody logged in.
7. Terminal: `uv pip install --python .venv/bin/python aiortc`, `sudo apt install tmux`, then the same for `chessbot-shell.service`.
