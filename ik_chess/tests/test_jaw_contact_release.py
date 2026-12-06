"""Jaw contact model and the jaw-opening kick (#364). One piece alone on the board, the white robot picks it, carries it two squares and puts it down; measured just before the jaws open and 0.4 s after.

LIMITS AND THEIR SOURCES (nothing here is tuned to pass):
 * PAD_COMPRESSION_MAX_MM = 1.0: the pads are rubber bands on rigid printed jaws, so a pad cannot compress by more than its thickness. Alliance size-33 office bands are listed at a 0.04 in (1.0 mm) gauge by several retailers
   (0.03 in on one listing, about 0.035 in on another; read from search-result snippets, the listing pages returned HTTP 403, and the manufacturer's size chart gives no thickness). A band wrapped double would allow 2.0 mm.
   PENDING the user's caliper measurement of their own band: replace this number with it.
 * KICK_BUDGET_MM = 1.7: a released piece must stay inside the re-pick grasp tolerance, (OPEN_EXTRA - 2 x GRIP_MARGIN) / 2 = (9 - 2 x 2.8) / 2 mm, the conservative circle derived by the offset agent (Motion.grasp_tol on branch
   offset-aware, #293 / cb-rix3; the Nov 21 measured tolerance is about -2.8 / +6 mm along the jaw axis). The Nov 21 camera audit's placement errors (4-10 mm, cameras good to about +-4 mm, not split by phase) cannot supply a limit.
 * REGRESSION GUARDS (not physical limits): the maximum measured with STIFF_PAD_CONTACT at friction 0.8 over ALL eight hops of the matrix and seeds 5, 11 and 23 (kick 0.75 mm, a knight at seed 23; compression 0.41 mm; dibs 7723, 7820, 7821), times 1.25.
Since the user's decision of 2026-12-01 (#364) the DEFAULT world is the stiff pad at friction 0.8 and these limits are tested on it; the old soft jaw (SOFT_JAW_CONTACT) is kept only to show it is outside them. No xfail.
World construction with the stiff-jaw solimp needs a larger MuJoCo arena because the two robots start inside each other (#369): scene.ARENA_BYTES provides it, no environment variable is set here."""
import gc
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import GRIP_MARGIN, OPEN_EXTRA, Skills  # noqa: E402
from ik_chess import scene  # noqa: E402
from ik_chess.scene import JAW_CONTACT, SOFT_JAW_CONTACT, STIFF_PAD_CONTACT  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

PAD_COMPRESSION_MAX_MM = 1.0
KICK_BUDGET_MM = (OPEN_EXTRA - 2 * GRIP_MARGIN) / 2 * 1000
GUARD_KICK_MM = 0.75 * 1.25
GUARD_COMPRESSION_MM = 0.41 * 1.25
HOPS = [("pawn", chess.PAWN, "e2", "e4"), ("pawn", chess.PAWN, "a2", "a3"), ("knight", chess.KNIGHT, "b1", "c3"), ("rook", chess.ROOK, "a1", "a4"), ("queen", chess.QUEEN, "d1", "d4")]


def run_hop(kind_piece, frm, to, mu, contact, monkeypatch):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.0, knight_tidy=True, jaw_mu=mu, jaw_contact=contact)
    b = chess.Board(None)
    b.set_piece_at(chess.parse_square(frm), chess.Piece(kind_piece, chess.WHITE))
    w.setup(b)
    w.reset_arms()
    k = L.robot_of_color(True)
    mo = Skills(w, k, log=None)
    name = next(n for n, v in w.where.items() if v == ("sq", frm))
    m, d = w.m, w.d
    pg = set(int(g) for g in mo.cl.piece_g[name])
    ag = set(int(g) for g in mo.cl.arm_g.tolist())
    st = {}
    _open = mo._open

    def deepest():
        pen = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
                pen = max(pen, -float(c.dist) * 1000)
        return pen

    def open_wrap(g, rate=1.5):
        if "p" not in st:
            st["p"] = np.array(w.pos(name), float)
            st["pen"] = deepest()
        return _open(g, rate=rate)

    mo._open = open_wrap
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
    mo.place(np.asarray(L.square_xy(to), float), where=("sq", to))
    mo.srv.wait(0.4)
    kick = float(np.linalg.norm(np.array(w.pos(name), float)[:2] - st["p"][:2]) * 1000)
    out = dict(kick_mm=kick, compression_mm=st["pen"], tilt=float(w.tilt_deg(name)))
    del mo, w
    gc.collect()
    return out


def test_jaw_contact_is_a_per_world_value(monkeypatch):
    """The pad contact parameters live in the world (like jaw_mu), never in module state: two worlds built in one process keep their own."""
    L = layout_for(0.057, "long", two_robots=False, border=0.025, piece_set="polyhaven_staunton")
    a = SimWorld(L, seed=1, arm="long", jaw_contact=SOFT_JAW_CONTACT)
    b = SimWorld(L, seed=1, arm="long")
    def jaw_geoms(w):
        return [g for g in range(w.m.ngeom) if w.m.body(int(w.m.geom_bodyid[g])).name.endswith(("moving_jaw_so101_v1", "gripper")) and w.m.geom_priority[g] == 1 and w.m.geom_condim[g] == 6]
    ga, gb = jaw_geoms(a), jaw_geoms(b)
    assert ga and gb
    assert not any(np.allclose(a.m.geom_solimp[g], STIFF_PAD_CONTACT["solimp"]) for g in ga)          # the soft world keeps MuJoCo's own solimp
    assert all(np.allclose(b.m.geom_solimp[g], STIFF_PAD_CONTACT["solimp"]) for g in gb)              # the default world is stiff
    assert all(np.allclose(b.m.geom_solref[g], JAW_CONTACT["solref"]) for g in gb)


@pytest.fixture(scope="module")
def stiff_results():
    mp = pytest.MonkeyPatch()
    try:
        return {(k, f): run_hop(p, f, t, None, None, mp) for k, p, f, t in HOPS}          # no arguments: the DEFAULT world (stiff pads, friction 0.8)
    finally:
        mp.undo()


@pytest.mark.parametrize("kind,frm", [(k, f) for k, _, f, _ in HOPS])
def test_stiff_pads_at_friction_08_meet_the_physical_limits(stiff_results, kind, frm):
    r = stiff_results[(kind, frm)]
    assert r["compression_mm"] <= PAD_COMPRESSION_MAX_MM, f"pad sank {r['compression_mm']:.2f} mm into the {kind}: more than a rubber band is thick"
    assert r["kick_mm"] <= KICK_BUDGET_MM, f"the {kind} moved {r['kick_mm']:.2f} mm while the jaws opened (budget {KICK_BUDGET_MM:.1f} mm)"


@pytest.mark.parametrize("kind,frm", [(k, f) for k, _, f, _ in HOPS])
def test_stiff_pads_regression_guard(stiff_results, kind, frm):
    """Regression guard, NOT a physical limit: 1.25 x the maximum measured at the recommended setting over three seeds and eight hops."""
    r = stiff_results[(kind, frm)]
    assert r["kick_mm"] <= GUARD_KICK_MM and r["compression_mm"] <= GUARD_COMPRESSION_MM, r


def test_the_default_is_the_stiff_pad_at_friction_08():
    """The user's decision of 2026-12-01 (#364): stiff pads with the rubber-band friction. A world built with no arguments carries both."""
    assert scene.jaw_mu() == 0.8
    L = layout_for(0.057, "long", two_robots=False, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=1, arm="long")
    assert w.jaw_mu == 0.8 and w.jaw_contact == STIFF_PAD_CONTACT


def test_the_old_soft_jaw_is_outside_the_physical_limits(monkeypatch):
    """Why the default changed: the old soft jaw (SOFT_JAW_CONTACT, kept only for comparisons) sinks a pawn more than a rubber band is thick."""
    r = run_hop(chess.PAWN, "e2", "e4", 0.8, SOFT_JAW_CONTACT, monkeypatch)
    assert r["compression_mm"] > PAD_COMPRESSION_MAX_MM, r
