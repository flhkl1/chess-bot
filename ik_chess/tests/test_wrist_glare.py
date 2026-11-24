"""Wrist look at a corner rook whose top face glares (issue #112): the recorded states are from the six-piece #128 run (mu 0.3). Needs MuJoCo (osmesa): run through dibs, 3 GB.
Frame 2956 (second look at a8): the estimate was 0.6 mm off but the score collapsed to -0.2 (a hole in the black-piece mask where the top face reflects), so the confirm gate refused the grasp.
Frame 1087 (first look, oblique): a good look that must not change."""
from pathlib import Path
import mujoco
import numpy as np
from ik_chess.geometry import default_square, layout_for
from ik_chess.world import SimWorld
from ik_chess.vision import Refiner, fill_small_holes

FX = Path(__file__).parent / "fixtures"
# The two recorded states come from the #128 run, which built the polyhaven pieces at 1.5079x (the square / 30.9 mm scaling that #146 removed: pieces are now absolute, scale 1.0).
# The recorded arm pose and piece placement only reproduce the glare in that scene, so the fixture pins its own scale (an explicit piece_scale is the layout's documented expert override).
# Regression introduced by d0c3a212 (#146), bisected: passes on its parent, fails with scores (-0.17, 0.08).  TODO(#207): re-record both looks at the real piece size and drop the pin.
RECORDED_PIECE_SCALE = 1.507936507936508


def _look(fill, which):
    L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton", piece_scale=RECORDED_PIECE_SCALE)
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.1, knight_tidy=True)
    w.d.qpos[:] = np.load(FX / which)
    mujoco.mj_forward(w.m, w.d)
    loc = Refiner(w, 0.0, 0.0, seed=7).loc[1]
    loc.fill_holes = fill
    est, sc = loc.locate("rook", False, L.square_xy("a8"))
    true = w.pos("b_R_0")[:2]
    return float(sc), float(np.linalg.norm(est - true) * 1000)


def test_glare_look_scores_usable_with_hole_filling_and_not_without():
    s0, e0 = _look(False, "wrist_a8_glare_qpos.npy")
    s1, e1 = _look(True, "wrist_a8_glare_qpos.npy")
    assert s0 < 0.12                      # the reproduction: the unfixed score is unusable
    assert s1 > 0.3 and e1 < 1.5, (s1, e1)


def test_good_oblique_look_is_unchanged_by_hole_filling():
    s0, e0 = _look(False, "wrist_a8_good_qpos.npy")
    s1, e1 = _look(True, "wrist_a8_good_qpos.npy")
    assert s0 > 0.5 and abs(s1 - s0) < 0.1 and e1 < 1.5, (s0, s1, e1)


def test_fill_small_holes_keeps_border_connected_and_large_holes():
    m = np.zeros((40, 40), np.uint8)
    m[5:25, 5:25] = 1
    m[12:16, 12:16] = 0                   # small enclosed hole: filled
    m[30:39, 0:10] = 1
    m[30:39, 2:8] = 0                     # touches the image border: stays
    f = fill_small_holes(m, 30)
    assert f[13, 13] == 1 and f[33, 4] == 0
    m2 = m.copy(); m2[8:22, 8:22] = 0     # a big hole (196 px) with limit 30: stays
    assert fill_small_holes(m2, 30)[14, 14] == 0
