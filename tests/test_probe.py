import sys

import numpy as np

sys.path.insert(0, "src/pieces/probe")
from core import expected_gain, fuse, plan_probes, uncertainty, wrist_confusion
from viewpoint import plan_viewpoint, square_xy


def test_fuse_identity_and_normalised():
    p = np.random.default_rng(0).dirichlet(np.ones(13), 5)
    f = fuse(p, p, 1.0, 1.0, np.full(13, 1 / 13))
    assert np.allclose(f.sum(1), 1)
    assert (f.argmax(1) == p.argmax(1)).all()
    # a flat wrist look leaves the overhead posterior unchanged
    assert np.allclose(fuse(p, np.full((5, 13), 1 / 13), 1.0, 1.0, np.full(13, 1 / 13)), p, atol=1e-9)


def test_planner_picks_uncertain_square():
    post = np.full((64, 13), 1e-4)
    post[:, 0] = 1.0
    post /= post.sum(1, keepdims=True)
    post[27] = np.full(13, 1e-3)
    post[27, 5] = 0.5
    post[27, 3] = 0.45
    post /= post.sum(1, keepdims=True)
    C = wrist_confusion(np.arange(13).repeat(10), np.arange(13).repeat(10))
    assert plan_probes(post, 1, C, "eer")[0] == 27
    assert plan_probes(post, 1, policy="entropy")[0] == 27
    assert uncertainty(post)["alt"][27] in (3, 5)
    assert expected_gain(post, C)[27] > expected_gain(post, C)[0]


def test_viewpoint_clear_of_tall_neighbour():
    classes = np.zeros(64, int)
    t = 27
    classes[t] = 3
    classes[t - 8] = 6  # tall king on the rank below (towards the base side y<0)
    v = plan_viewpoint(t, classes)
    assert v["clear"] and v["in_reach"]
    assert 30 <= v["elevation"] <= 60
    z = v["pose"][:3, 2]
    assert np.allclose(np.linalg.norm(z), 1) and np.allclose(v["pose"][:3, 3] + 0, v["position"])
    assert np.allclose(square_xy(0), [-3.5 * 30.9, -3.5 * 30.9])
