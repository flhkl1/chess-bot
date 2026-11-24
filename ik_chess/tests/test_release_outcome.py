"""The release check used to say "stuck in the gripper" whenever the piece's centre was more than 6 mm above the board. A pawn that was squeezed out of
the jaws during the lift and toppled onto the board (tilt ~105 deg, centre ~11 mm up, touching only the board) got that message too (#260 diagnosis:
b_P_4 at IK_NOSLIP=5). The classifier must tell the three cases apart so a failure names its real cause. Pure function, no sim. Run from ik_chess/."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.motion import release_outcome  # noqa: E402

BOARD_UP = 0.006     # the release check's height limit (m)


@pytest.mark.parametrize("height,tilt,touches,want", [
    (0.0, 0.0, False, "ok"),                          # standing on its square
    (0.004, 5.0, False, "ok"),                        # within the limit
    (0.0109, 104.3, False, "toppled"),                # lying on the board, jaws clear: the #260 pawn
    (0.0109, 104.3, True, "toppled"),                 # lying down but a jaw still brushes it: still toppled, not held
    (0.030, 2.0, True, "held"),                       # upright, high above the board, pad contact: still in the jaws
    (0.012, 8.0, True, "held"),                       # wedged on a pad, only slightly tilted
    (0.030, 2.0, False, "lost"),                      # in the air and nothing touching: lost from the grasp
])
def test_release_outcome(height, tilt, touches, want):
    assert release_outcome(height, tilt, touches, BOARD_UP) == want
