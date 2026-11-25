"""The reader's warnings reach the runner log: ReaderBridge.read_views surfaces them and logs each at WARNING level."""
import logging
from types import SimpleNamespace

import numpy as np

from ik_chess.perception.reader_bridge import ReaderBridge

MSG = "view too steep / reading not trusted: camera elevation 80 deg is above the calibrated range; uncalibrated: probe"


def _fn(warnings):
    def read_views(views):
        out = SimpleNamespace(probs=np.full((64, 13), 1 / 13), board_conf=0.5)
        if warnings is not None:
            out.warnings = warnings
        return out
    return read_views


def test_warnings_are_returned_and_logged(caplog):
    with caplog.at_level(logging.WARNING, logger="perception.reader"):
        out = ReaderBridge(read_views=_fn([MSG])).read_views([])
    assert out.warnings == [MSG]
    assert any(r.levelno == logging.WARNING and "view too steep / reading not trusted" in r.getMessage() for r in caplog.records)


def test_no_warnings_no_noise(caplog):
    with caplog.at_level(logging.WARNING, logger="perception.reader"):
        out = ReaderBridge(read_views=_fn(None)).read_views([])
    assert out.warnings == [] and not caplog.records
