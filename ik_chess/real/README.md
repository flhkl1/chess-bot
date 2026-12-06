# ik_chess/real: the IK chess player on the real SO-101

Code that runs the sim planner's motions on the physical arm, safely. Issue [#28](https://github.com/flhkl1/chess-bot/issues/28), PR [#38](https://github.com/flhkl1/chess-bot/pull/38).
**Default = dry run: nothing opens a serial port or a camera unless you pass `--execute` or `--hover` and type `MOVE THE ARM`.**

Start here
- Directions, empty table to filmed game, with the test ladder and troubleshooting: [`../docs/REAL_ROBOT.md`](../docs/REAL_ROBOT.md) (test ladder = section 7).
- Filming the demo video: [`../docs/DEMO_VIDEO.md`](../docs/DEMO_VIDEO.md).

Related work
| Topic | Where |
|---|---|
| The sim player and planner (#28, #33) | [`../README.md`](../README.md), [`../docs/REPORT.md`](../docs/REPORT.md) |
| Board geometry, `board_model.json` (#35) | [`../../docs/board_geometry.md`](../../docs/board_geometry.md), `src/robot/board_geometry.py` |
| Wrist probe, calibrated per-square uncertainty (#21, PR #25) | `src/pieces/probe/` |
| Piece recognition and the rules layer (#7) | `src/pieces/`, `src/pieces/rules/` |
| The extended arm (#31) and its print kit (#32) | [`../../hardware/so101_extended_print/README.md`](../../hardware/so101_extended_print/README.md), `src/robot/arms/` |

Run: `PY=.venv/bin/python; $PY ik_chess/real/run.py --help`. Tests (no hardware, about 4 min): `$PY -m pytest ik_chess/real/tests -q`.

| File | What |
|---|---|
| `cli.py`, `run.py` | commands: selfcheck, plan, move, hover-test, game, touch, teach, fk, handeye-capture, handeye-solve |
| `session.py` | one run: dry-run / hover / slow / full, one move, whole game, wrist looks, safe finish |
| `twin.py` | the planner on a MuJoCo twin, returns joint trajectories |
| `safety.py`, `replay.py` | independent limits, retiming, e-stop, tracking error, jaw check |
| `driver.py` | units (model rad <-> LeRobot), LeRobot driver (lazy import), mock arm |
| `boardlayout.py`, `touch.py`, `teach.py` | board model -> layout (explicit robot colour), touch refinement, clock/tray teaching |
| `recogniser.py`, `piece_server.py`, `perception.py` | overhead piece recogniser (CPU ViT-S, optional server), rules layer, diff reader, verification |
| `handeye.py`, `refine.py` | wrist hand-eye calibration, wrist piece locator and occupancy look |
| `recorder.py`, `cameras.py` | demo-video recording, camera grabbers |
