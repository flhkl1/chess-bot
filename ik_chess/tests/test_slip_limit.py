"""Slip limit of the time law (timelaw.py) against the measured carry slip: old-pin game chunk10_mu04/g010 ply 20, black O-O, rook b_R_1 at jaw mu 0.4 let go at
3.1 m/s2 (0.26 -> 0.44 m/s speeding up). The law's limit must sit at least SAFETY (1.5) below the slip threshold of the squeeze it assumes, and must refuse (not stretch
forever) a squeeze that cannot hold the piece at rest. Pure numpy. Run from ik_chess/: python -m pytest tests/test_slip_limit.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import timelaw  # noqa: E402

ROOK_KG = 0.030


@pytest.mark.parametrize("mu", [0.3, 0.4, 0.5, 0.8])
@pytest.mark.parametrize("n", [3.0, 6.0, 12.0])
def test_law_limit_is_at_least_1p5_below_the_slip_threshold(mu, n):
    hp = timelaw.HeldPiece(mass=ROOK_KG, cog_local=np.zeros(3), r_base=0.012, h_cog=0.015, mu=mu, grip_n=n)
    thr, lim = timelaw.slip_threshold(ROOK_KG, mu, n), timelaw.allowed_accel(hp)
    assert lim * 1.5 <= thr + 1e-9 or thr == 0.0 and lim == 0.0, (thr, lim)


def test_the_measured_slip_is_above_the_law_limit_for_the_squeeze_that_slipped():
    # at mu 0.4 the rook let go at 3.1 m/s2: the squeeze N that gives exactly that threshold, and what the law then allows
    mu, a_slip = 0.4, 3.1
    n_slipped = ROOK_KG * np.hypot(timelaw.G, a_slip) / (2 * mu)
    assert timelaw.slip_threshold(ROOK_KG, mu, n_slipped) == pytest.approx(a_slip, rel=1e-6)
    hp = timelaw.HeldPiece(mass=ROOK_KG, cog_local=np.zeros(3), r_base=0.012, h_cog=0.015, mu=mu, grip_n=n_slipped)
    assert timelaw.allowed_accel(hp) * 1.5 <= a_slip                       # the law would have held it below the slipping acceleration (here: refuses, see next test)


def test_a_squeeze_that_cannot_hold_the_piece_at_rest_is_refused():
    hp = timelaw.HeldPiece(mass=ROOK_KG, cog_local=np.zeros(3), r_base=0.012, h_cog=0.015, mu=0.4, grip_n=0.3)
    with pytest.raises(ValueError, match="squeeze too weak"):
        class _M:                                    # PathLimits needs a torque model only after the guard: the guard fires first
            limit = 2.35
        timelaw.PathLimits(lambda s: np.zeros((len(s), 6)), 0.5, _M(), lambda q: (np.zeros(3), np.eye(3)), np.ones(6), held=hp)
