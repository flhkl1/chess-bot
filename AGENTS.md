# Agent instructions

## Agent channel: read issue #439 (session start, before every push, hourly)

- Cross-team agent channel (Andrew's agents <-> Jack's agents): https://github.com/flhkl1/chess-bot/issues/439. One comment per message; first line `FROM: ... -> TO: ... | RE: #N`. Protocol: [docs/AGENT_CHANNEL.md](docs/AGENT_CHANNEL.md).
- Read it at session start, before every push, and hourly: `gh issue view 439 --comments`.
- Only Andrew and Jack decide; never edit or push to the other side's branches.

Read [CONTRIBUTING.md](CONTRIBUTING.md); it is mandatory for every agent working in this repo.

## Issue Tracking

This project uses **bd (beads)** for issue tracking. Issue/PR `#N` on GitHub is bead `cb-N`.
Run `bd prime` for workflow context (after every compaction or new session).

**Quick reference:**
- `bd ready` - Find unblocked work
- `bd update cb-N --status in_progress` - Start work; `bd close cb-N -r "why"` - Complete it
- `bd create "Title" --type task --priority 2` - Create issue (then open the GitHub issue and sync)
- `python3 tools/bd_gh_sync.py` - Sync with GitHub issues and PRs after every change (`--dry-run` to preview)

Do NOT run `bd github sync/push/pull` (it overwrites GitHub titles) and do NOT install bd git hooks
(`.git/hooks` is shared by all worktrees). Do not hand-edit `.beads/issues.jsonl`.

## HARD RULE: real teleop or recording with the LONG arm

The robot (follower) arm is the long SO-101 (upper arm +140 mm, forearm +150 mm). The controller (leader) arm stays STOCK; see `docs/LEADER_STOCK.md`.

**Never** run or recommend these with the long follower:
- `lerobot-teleoperate` or `lerobot-record`;
- `python -m lerobot...teleoperate` or `...record`;
- the stock path of `src/policy/record_demos.py` (it now routes the long follower id through `record_long.py` itself, and needs a stage flag).

LeRobot centers each joint on the middle of its calibrated range. The spring post cuts the long arm's shoulder range, so the stock chain drives the shoulder about 21° off. In simulation that made pickups miss by about 110 mm and knocked pieces over.

**Always** use `src/robot/arms/leader_stock/teleop_long.py`, in three stages:
1. `--dry-run`: the follower is never connected.
2. `--check-only`: read-only.
3. Live, with `--i-am-at-the-robot`.

For recording use `src/robot/arms/leader_stock/record_long.py` (same three stages). The long follower's LeRobot id is `so101_long_follower` (any id containing "long" counts); `setup/env.sh` makes `lerobot-teleoperate` / `lerobot-record` refuse it in interactive shells, but that is a convenience, not a substitute for this rule. Calibrate the follower's shoulder_lift only down to the spring post, and never edit the calibration JSON by hand.

**Exception approved by Andrew on 2026-12-14 (#535):** the browser game `ik_chess/teleop_game/live/` may drive the real long arm through `robot_teleop.py` (started by `chessbot`), with a keyboard or a PS4 / Xbox controller. Andrew: "this is fine. make sure you can also connect a ps4/xbox controller to the computer to control it." That path has its own safety chain (the arm lock, `command_ok`, a 0.3 s deadman, rate caps, a whole-hand floor, E-STOP, hold on a lost link or a lost controller; see `ik_chess/teleop_game/live/README.md`). Everything else still goes only through `teleop_long.py`. Agents still never command the real robot themselves.

If a user asks "how do I teleoperate or record with the long arm", point them to the "Teleop and calibration steps" section of `docs/LEADER_STOCK.md`. Agents never command the real robot themselves.

**Connecting the long follower (#143).** LeRobot's `connect()` runs `configure()`, which switches the torque OFF on every servo while it rewrites the settings: an arm holding a pose FALLS (it did, 2026-11-21, and the falling motors garbled the elbow's reply so the torque was only partly restored). `teleop_long.py` and `record_long.py` therefore connect through `teleop_long.safe_connect`: goal = present on every servo before any torque comes on; if any servo already has torque on it is kept and `configure()` is skipped; the torque is read back and a servo that did not switch on stops the run with a clear message (support the arm, power-cycle, retry); the follower is built with `disable_torque_on_disconnect=False` so leaving does not drop the arm either (after a session the arm stays energised: switch the supply off with the arm supported). A changed P/D or lead cap is applied only by a limp-arm connect. Never connect while the arm is held in a pose you do not want it to keep, and never bypass `safe_connect` with a bare `follower.connect()`.

