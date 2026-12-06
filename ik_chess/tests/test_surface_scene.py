"""Sim boards with a real surface (ridge, roll-up): pieces must rest ON it (within 0.5 mm, upright to the local normal), and the world's
truth/sanity helpers must work on it. Run from ik_chess/: python -m pytest tests/test_surface_scene.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import Layout, layout_for  # noqa: E402
from ik_chess.surface import BoardSurface, ridge_surface, rollup_surface  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _layout(kind):
    L = layout_for(0.0309, "short")
    S = ridge_surface(L, kink_deg=2.0) if kind == "ridge" else rollup_surface(L, bow_mm=3.0, twist_mm=1.5, edge_curl_mm=2.0)
    return L.with_(surface=S)


@pytest.mark.parametrize("kind", ["ridge", "rollup"])
def test_pieces_rest_on_the_surface(kind):
    L = _layout(kind)
    w = SimWorld(L, seed=1, arm="short", offset_frac=0.0)
    on = [n for n in w.names if w.where.get(n, ("",))[0] == "sq"]
    assert len(on) == 32
    worst = 0.0
    for n in on:
        p = w.pos(n)
        base = p[2]                    # piece frame origin = base centre
        worst = max(worst, abs(base - L.top_at(p[:2])))
        assert w.tilt_deg(n) < 5.0, (n, w.tilt_deg(n))
    assert worst < 0.0008, f"{kind}: piece bases are {worst * 1000:.2f} mm off the surface"
    assert not w.sanity()
    assert len(w.truth_squares()) == 32
