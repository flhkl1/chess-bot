"""Real-robot side of the IK-only chess player (issue #28).

The planner runs unchanged on a MuJoCo twin of the arm; the resulting joint trajectory is validated by an
independent safety layer and only then streamed to the SO-101 (LeRobot `so101_follower`).

SAFETY: nothing in this package moves a robot unless you pass `--execute` or `--hover` AND type the confirmation
word. The default everywhere is a dry run (plan only, no hardware is opened).

Import path: this directory's parent (`ik_chess/`) must be on sys.path so that both `real` and the sim package
`ik_chess` (ik_chess/ik_chess) resolve; `real.paths` does that for you.
"""
from . import paths  # noqa: F401  (side effect: sys.path)
