"""Expected in-jaw z slip of a held piece (#261, #391): the believed pose of the held piece in the gripper frame (Motion.rel, set at the close) never changes afterwards, but the piece slides in the pads
while the arm lifts and carries (measured in the sim: a knight ends 1.0-1.4 mm LOWER than believed, a pawn 0.4 mm), so the put-down presses it into the board (TCP up to 0.9 mm above the commanded height) and
the TCP drops when the jaw opens. The correction belongs in the believed pose.

SLIP_Z_M maps (piece letter, pad model) -> signed slip in metres, ACTUAL minus BELIEVED along the gripper frame's z (negative: the piece hangs lower than believed). It is EMPTY on purpose: the numbers come
from contact's per-piece, per-pad sweep (#368, #391) and are not invented here. A value measured at grasp time (wrist camera, real servo load) goes through Motion.set_in_jaw_slip_z and replaces the table entry."""

SLIP_Z_M: dict = {}                    # (piece letter "P N B R Q K", pad model) -> metres; empty until the sweep lands
DEFAULT_PAD = "soft"                   # the pad model of a world that does not name one


def expected_slip_z(piece_letter, pad=DEFAULT_PAD):
    """Table value for the piece, 0.0 when the table has none (then nothing changes)."""
    return float(SLIP_Z_M.get((piece_letter, pad), SLIP_Z_M.get((piece_letter, None), 0.0)))
