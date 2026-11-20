"""Slip limit of the time law (timelaw.py) from the MEASURED capacity table (scripts/grip_probe.py -> assets/slip_table.json).
Measured carry slip: old-pin game chunk10_mu04/g010 ply 20 (black O-O), rook b_R_1 at jaw mu 0.4 let go at 3.1 m/s2 (speeding up, 0.26 -> 0.44 m/s). The law must hold the carry
to at least SAFETY (1.5) below a measured slip acceleration, and must refuse (the executor keeps the old law) where there is no measured limit.
Pure numpy. Run from ik_chess/: python -m pytest tests/test_slip_limit.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import timelaw  # noqa: E402

ROOK_TABLE = {"0.4": {"rook": {"a_slip": {"close": 3.1, "face": 9.0, "tips": 6.0}}}, "0.8": {"rook": {"a_slip": {"close": 7.0, "face": 20.0, "tips": 12.0}}}}


class _TM:
    limit = 1e6

    def tau(self, q, v, a):
        return np.zeros(5)


def _straight_x(held, S=0.3):
    """A horizontal straight TCP path along the gripper's closing axis x (R = I), one joint standing in for the path parameter."""
    sp = lambda s: np.stack([np.asarray(s, float)] + [np.zeros(len(np.atleast_1d(s)))] * 5, -1)
    fk = lambda q5: (np.array([q5[0], 0.0, 0.1]), np.eye(3))
    return timelaw.PathLimits(sp, S, _TM(), fk, np.full(6, 100.0), held=held)


def test_table_interpolates_in_mu_and_is_conservative_outside():
    a04 = timelaw.slip_limits("rook", 0.4, ROOK_TABLE)
    assert a04[0] == pytest.approx(3.1 / timelaw.SAFETY)
    a06 = timelaw.slip_limits("rook", 0.6, ROOK_TABLE)
    assert a06[0] == pytest.approx((3.1 + 7.0) / 2 / timelaw.SAFETY)
    assert timelaw.slip_limits("rook", 0.2, ROOK_TABLE)[0] == pytest.approx(3.1 * 0.5 / timelaw.SAFETY)       # below the table: scaled down
    assert timelaw.slip_limits("rook", 2.2, ROOK_TABLE)[0] == pytest.approx(7.0 / timelaw.SAFETY)             # above: held at the highest
    assert timelaw.slip_limits("king", 0.4, ROOK_TABLE) is None


def test_law_caps_the_acceleration_below_the_measured_slip_with_margin_1p5():
    hp = timelaw.HeldPiece(typ="rook", axis_a=timelaw.slip_limits("rook", 0.4, ROOK_TABLE), mass=0.03, cog_local=np.zeros(3), r_base=0.012, h_cog=0.015, mu=0.4)
    pl = _straight_x(hp)
    k = pl.n // 2
    assert pl.HI[k, 0] <= 3.1 / 1.5 + 1e-9, pl.HI[k, 0]                  # speeding up along the closing axis: the g010 slip direction, at most the slip / 1.5
    assert pl.LO[k, 0] >= -3.1 / 1.5 - 1e-9
    v, t = pl.profile()
    sd = np.gradient(v ** 2 / 2, pl.s)                                     # sddot = d(v^2/2)/ds
    assert np.abs(sd).max() <= 3.1 / 1.5 + 1e-6, np.abs(sd).max()


def test_a_higher_friction_pad_is_faster():
    mk = lambda mu: timelaw.HeldPiece(typ="rook", axis_a=timelaw.slip_limits("rook", mu, ROOK_TABLE), mass=0.03, cog_local=np.zeros(3), r_base=0.012, h_cog=0.015, mu=mu)
    ts = [_straight_x(mk(mu)).profile()[1][-1] for mu in (0.4, 0.8)]
    assert ts[1] < ts[0], ts


def test_no_measured_table_means_the_law_refuses():
    hp = timelaw.HeldPiece(typ="rook", axis_a=None, mass=0.03, cog_local=np.zeros(3), r_base=0.012, h_cog=0.015, mu=0.4)
    with pytest.raises(ValueError, match="no measured slip limit"):
        _straight_x(hp)
