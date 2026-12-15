"""#239: a piece must not sink into the board under the jaws' squeeze. At MuJoCo's default board contact (solref 0.02, priority-1 slab) a polyhaven pawn was pressed up to 3.9 mm into a FLAT board during a grasp and carry (knight 0.8,
rook 0.6), and rested 0.1 mm low after release: a soft-contact artifact, not board compliance. The board, lips and trays now take one named constant, scene.BOARD_CONTACT. Limits (never loosened to pass): peak press depth while held
under 1.0 mm, at rest after release under 0.2 mm. One world (about 1 GB): run through dibs. From ik_chess/: python -m pytest tests/test_board_penetration.py -q"""
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import scene  # noqa: E402
from ik_chess.arm import TrackingError  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from simtest import band  # noqa: E402
from simtest.trace import lowest_z  # noqa: E402

PEAK_LIMIT_MM, REST_LIMIT_MM = 1.0, 0.2


def test_the_board_geoms_take_the_named_contact_constant():
    assert hasattr(scene, "BOARD_CONTACT"), "scene.BOARD_CONTACT (solref, solimp for the board, lips and trays) is missing"
    w = band.build_world("polyhaven_staunton", "long", 5)
    for g in range(w.m.ngeom):
        n = w.m.geom(g).name or ""
        if n == "board_slab" or n.startswith(("lip_", "tray")) and not n.startswith("tray_"):
            assert np.allclose(w.m.geom_solref[g], scene.BOARD_CONTACT["solref"]), n
            assert np.allclose(w.m.geom_solimp[g], scene.BOARD_CONTACT["solimp"]), n


# rook: no xfail since PR #610. With the long arm's default lift floor at the shoulder mount (-50 deg; user 2026-12-10: "Please remove any hard limits
# in the code that would have prevented such planning.") the rook is held and placed under the servo-lag default; with the spring's -7 deg floor
# (IK_SPRING=spring70, main's default before the merge) it is still lost before the release (#523), as on main (A/B 2026-12-11, PR #610).
@pytest.mark.parametrize("typ", [pytest.param("pawn", marks=pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece")), pytest.param("knight", marks=pytest.mark.xfail(condition=os.environ.get("GITHUB_ACTIONS") != "true", strict=True, raises=(AssertionError, Fail, TrackingError), reason="#466 (passes on GitHub runners, platform-dependent: local 6.6 mm tracking error vs 4.4 mm limit; ci/README.md Parity): long arm at the current spring's -7 deg floor this scenario fails (it passes with IK_SPRING=post, -55); fixed by the spring fix (#138/#464) or new layouts (#345)")), pytest.param("rook")])
def test_a_grasp_and_place_does_not_press_the_piece_into_the_board(typ):
    w = band.build_world("polyhaven_staunton", "long", 5)
    L = w.L
    name = min([n for n in w.names if n.startswith("w_" + band.TYPES[typ] + "_")], key=lambda n: abs("abcdefgh".index(w.square_of(n)[0]) - 3.5))
    w.reset_arms()
    mo = Skills(w, 0)
    peak = [0.0]

    def hook(srv):
        if mo.held == name:
            peak[0] = max(peak[0], L.board_top - lowest_z(w, name))
    w.clock.hooks.append(hook)
    mo.pick(name, w.pos(name)[:2])
    mo.place(L.square_xy("c4"))
    mo.go_home()
    rest = L.board_top - lowest_z(w, name)
    assert 1000 * peak[0] < PEAK_LIMIT_MM, f"{typ}: pressed {1000 * peak[0]:.2f} mm into the board while held (limit {PEAK_LIMIT_MM})"
    assert 1000 * rest < REST_LIMIT_MM, f"{typ}: rests {1000 * rest:.2f} mm below the surface (limit {REST_LIMIT_MM})"
