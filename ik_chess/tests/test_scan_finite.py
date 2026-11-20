"""#112: every square of a real (MuJoCo-rendered) board check has a finite estimate or an explicit found=False; numpy RuntimeWarnings from the fit are surfaced.
Needs MuJoCo (osmesa) and about 3 GB: run through dibs."""
import warnings
import chess
import numpy as np
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.boardscan import BoardScan


def test_every_square_finite_or_not_found():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.05, knight_tidy=True)
    w.reset_arms()
    sc = BoardScan(w, seed=3)
    b = chess.Board()
    seen = []
    for k in range(3):                                  # different sensor noise each scan
        with warnings.catch_warnings(record=True) as wr:
            warnings.simplefilter("always", RuntimeWarning)
            est = sc.scan(b)
        seen += [str(x.message) for x in wr]
        sqs = [s for s in est if not s.startswith("_")]
        assert len(sqs) == 32
        for s in sqs:
            e = est[s]
            assert "found" in e
            if e["found"]:
                assert all(np.isfinite(e[k]) for k in ("dx_mm", "dy_mm", "magnitude_mm", "sigma_mm", "conf")), (s, e)
            else:
                assert e["conf"] == 0.0 and not e["off_centre"]
    assert not seen, f"numpy RuntimeWarnings during scans (empty slice in the fit?): {seen}"      # was: board.py measure_thickness median of an empty strip range
