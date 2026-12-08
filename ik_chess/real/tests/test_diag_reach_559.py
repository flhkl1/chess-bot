"""TEMPORARY diagnostic for #559 (deleted in the next commit): per-height reach on the rig board, wooden set vs the nov21 set; prints only."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import pytest

from real.tests.test_wooden_set_559 import NOV21, WOOD, make_twin
from ik_chess.reach import check_reach


@pytest.mark.parametrize("name,prof,com", [("wood", WOOD, 5.0), ("nov21", NOV21, None)])
def test_diag(name, prof, com):
    tw = make_twin(prof, com)
    hs = {t: r["height_m"] for t, r in tw.grasp_report.items()}
    hs["z_top"] = tw.mo.z_top
    hs["pawn_default"] = tw.L.piece_height("pawn")
    for lab, h in sorted(hs.items(), key=lambda kv: kv[1]):
        rep = check_reach(tw.w, 0, 15.0, heights=[h])
        rep30 = check_reach(tw.w, 0, 40.0, heights=[h])
        print(f"DIAG {name} {lab} h={1000 * h:.1f}mm bad15={rep['bad']} need={{sq: v for sq, v in rep30['per_square'].items() if v is None or v > 0}}")
        print(f"DIAG {name} {lab} worst_tilt40={rep30['worst_tilt']} bad40={rep30['bad']} tall={ {k: v for k, v in rep30['per_square'].items() if v is None or v > 10} }")
