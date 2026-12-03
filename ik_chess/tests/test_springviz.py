"""Spring geometry vs the spec (src/robot/arms/README.md 'Shoulder spring') and the helix drawn by springviz."""
import mujoco
import numpy as np
import pytest

from ik_chess import scene, springviz
from ik_chess.geometry import layout_for


@pytest.fixture(scope="module")
def world():
    m, _ = scene.build(layout_for(0.057, "long", border=0.025, two_robots=False), arm="long", with_pieces=False)
    return m, mujoco.MjData(m)


def _length(world, deg):
    m, d = world
    d.qpos[:] = 0
    d.qpos[m.joint("r0_shoulder_lift").qposadr[0]] = np.radians(deg)
    mujoco.mj_forward(m, d)
    return d.ten_length[0] * 1000


def test_tendon_lengths_match_print_kit_table(world):
    # print kit README: 54 mm at -45 deg, 87 vertical, 120 at +30, 148 at +60
    for deg, mm in ((-45, 54), (0, 87), (30, 120), (60, 148)):
        assert abs(_length(world, deg) - mm) < 1.0


def test_working_force_within_spec(world):
    """The print kit's SPEC spring (0.302 N/mm, 70 mm, no initial tension: spring_law.OLD_TENDONS) pulls at most 26 N at +57 deg. Unchanged threshold: it checks the
    geometry against the spec spring. The user's MEASURED spring (2026-12-02) pulls 27.1 N there, above that 26 N working cap: see test_spring_law.py for what is asserted of it (the 40 N rating)."""
    from ik_chess import spring_law
    L = _length(world, 57)
    assert spring_law.force_sim(L / 1000, spring_law.OLD_TENDONS) <= 26.0


def test_tendon_hidden_and_helix_drawn(world):
    m, d = world
    assert m.tendon_group[0] == springviz.HIDE_GROUP
    _length(world, 30)
    r = mujoco.Renderer(m, 64, 64)
    r.update_scene(d)
    n0 = r.scene.ngeom
    assert springviz.draw(r.scene, m, d) > 300 and r.scene.ngeom > n0
    A = d.site_xpos[m.site("r0_spring_base").id]
    B = d.site_xpos[m.site("r0_spring_arm").id]
    n = d.xaxis[m.joint("r0_shoulder_lift").id]
    pts = springviz.polyline(A, B, n)
    ends = pts[[0, -1]]
    assert min(np.linalg.norm(ends - A, axis=1)) < springviz.HOOK_R + 1e-6 and min(np.linalg.norm(ends - B, axis=1)) < springviz.HOOK_R + 1e-6
    r.close()


def test_slack_spring_sags_not_compresses(world):
    m, d = world
    _length(world, -45)
    A = d.site_xpos[m.site("r0_spring_base").id]
    B = d.site_xpos[m.site("r0_spring_arm").id]
    pts = springviz.polyline(A, B, d.xaxis[m.joint("r0_shoulder_lift").id])
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()
    assert seg > np.linalg.norm(B - A) * 1.05          # the wire is longer than the chord: it bows
