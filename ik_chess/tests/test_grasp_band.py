"""#192: the grasp height the simulator uses for every piece type of every tested set sits inside that piece's grip band (derived from its mesh: pad on the straight body, surface normal within 10 deg of
horizontal, width fits the jaws), at least MARGIN mm from either edge. A type with NO straight band at the mesh resolution must carry an explicit flagged entry in assets/sim_grasp_heights.json (never silently).
Run from ik_chess/: python -m pytest tests/test_grasp_band.py -q"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion as MO  # noqa: E402
from ik_chess.geometry import PIECE_SETS  # noqa: E402
from ik_chess.grasp_band import PAD_DZ_MM, band_of, grip_bands  # noqa: E402
from ik_chess.grasp_height import load_sim_table, sim_overrides  # noqa: E402

SETS = ("polyhaven_staunton", "kripner", "fide_c02")
TYPES = ("king", "queen", "rook", "bishop", "knight", "pawn")
MARGIN_MM = 1.0


def chosen_mm(pset, typ):
    """The TCP height the sim player (Skills.spec) uses for this piece, without building a world."""
    ov = sim_overrides(pset, MO.GRASP_H)
    if typ in ov:
        return 1000.0 * ov[typ]
    g = MO.GRASP_H[typ] * PIECE_SETS[pset][typ]["h"] / PIECE_SETS["kripner"][typ]["h"]
    return 1000.0 * (g - (0.013 if typ == "knight" else 0.0))


@pytest.mark.parametrize("pset", SETS)
@pytest.mark.parametrize("typ", TYPES)
def test_chosen_height_is_inside_its_grip_band(pset, typ):
    h = chosen_mm(pset, typ)
    if not grip_bands(pset, typ):
        e = load_sim_table().get(pset, {}).get(typ)
        assert e and e.get("flagged") and e.get("reason"), f"{pset} {typ}: no straight band in the mesh and no flagged table entry"
        return
    b = band_of(pset, typ, h)
    assert b is not None, f"{pset} {typ}: TCP {h:.1f} mm (pad about {h - PAD_DZ_MM:.1f} mm) is on a slope; bands {[(round(x['lo_mm'], 1), round(x['hi_mm'], 1)) for x in grip_bands(pset, typ)]}"
    assert h - b["lo_mm"] >= MARGIN_MM - 1e-9 and b["hi_mm"] - h >= MARGIN_MM - 1e-9, f"{pset} {typ}: TCP {h:.1f} mm is within {MARGIN_MM} mm of the band edge {b['lo_mm']:.1f}..{b['hi_mm']:.1f}"
