"""Fixtures for test_calib.py, which was written as a script (`python test_calib.py`) whose __main__ block supplies `rng` and `fk_noise_mm`.
Same values as that block, so the pytest run and the script run check the same thing (#572)."""
import numpy as np
import pytest


@pytest.fixture
def rng():
    return np.random.default_rng(0)


@pytest.fixture
def fk_noise_mm():
    return 1.5
