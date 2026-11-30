"""Executed pick-and-place on ridge and roll-up boards through the dynamic sim (servos, contacts), full Player.play.
AWARE: the planner knows the surface (L.surface); CONTROL: the planner assumes today's flat board while the physics keeps the surface.
Run from ik_chess/: python -m pytest tests/test_surface_executed.py -q -s   (slow: ~5 min per move; run under dibs, ~3.5 GB)"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.surface import approach_tilt_deg, ridge_surface, rollup_surface  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

L0 = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
BOARDS = {"ridge": lambda: ridge_surface(L0, kink_deg=1.5), "rollup": lambda: rollup_surface(L0, bow_mm=4.0, twist_mm=3.0, edge_curl_mm=3.0)}
MOVES = ["g1f3", "d2d4", "f2f4"]                         # Nf3, d4, f4: pass on a FLAT board on the long arm (fide_c02 list); e2e4 does not (#192 wedged pawn grasp, #141 stall)


class _FlatPlannerView:
    """The world as the PLANNER sees it in the control: the layout without the surface. Everything else (physics, state, writes) goes to the real world, and the player's own
    checks keep the true layout, so only the planner's height / normal assumptions differ."""

    def __init__(self, w, L_flat):
        object.__setattr__(self, "_w", w)
        object.__setattr__(self, "L", L_flat)

    def __getattr__(self, k):
        return getattr(self._w, k)

    def __setattr__(self, k, v):
        setattr(self._w, k, v)


def _play(kind, uci, aware, seed=4, gh_bias=0.0):
    S = None if kind == "flat" else BOARDS[kind]()
    L = L0.with_(surface=S)
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    logs = []
    mos = [Skills(w, k, log=lambda *a: logs.append(" ".join(str(x) for x in a))) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
    pl.adjust = True
    for mo in mos:
        mo.gh_bias += gh_bias                              # experiment knob: shift every grasp height (m), e.g. -0.001 to the centre of the measured pawn window
    b = chess.Board()
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    name = pl.sq2name[uci[:2]]
    below = []                                            # INVARIANT: no piece below the board surface by more than 1 mm at rest, or by more than 4 mm while the jaws squeeze it (a flat-board place presses a pawn 4.3 mm in: that is issue #239, soft contact, and those cases stay red / strict xfail until the contact parameters are fixed), or below the floor plane
    press = {}                                            # fidelity metric: the deepest a piece was pressed into the surface while squeezed, mm (a soft-contact artifact; tighten solref/solimp/margin, not this test)

    def _squeezed(n):
        d, bid = w.d, w.bid[n]
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = int(w.m.geom_bodyid[c.geom1]), int(w.m.geom_bodyid[c.geom2])
            if bid in (b1, b2):
                o = b2 if b1 == bid else b1
                if w.m.body(o).name.startswith("r") and "_" in w.m.body(o).name:      # an arm body (r0_..., r1_...), not the board / floor / another piece
                    return True
        return False

    def _watch(srv, _n=[0], final=False):
        _n[0] += 1
        if (_n[0] % 5 and not final) or below:
            return
        for n in w.names:
            q = w.pos(n)
            on = L.square_of_xy(q[:2])
            if w.where.get(n, ("",))[0] == "off":
                continue
            depth = (L.top_at(q[:2]) - q[2]) * 1000 if on else -q[2] * 1000
            sq_ = depth > 1.0 and _squeezed(n)
            if sq_:
                press[n] = max(press.get(n, 0.0), depth)
            if q[2] < -0.0005 or (on and depth > (4.0 if sq_ else 1.0)):
                below.append(f"{n} base z {q[2] * 1000:.1f} mm at {on or 'off-board'} (surface {L.top_at(q[:2]) * 1000:.1f} mm, depth {depth:.1f} mm, {'squeezed' if sq_ else 'at rest'}) t={srv.d.time:.2f}")
                return

    mos[1].srv.hooks.append(_watch)
    if not aware:
        for mo in mos:                                    # the planner's flat assumption; the physics, the player's checks and the scene keep the surface
            mo.w = _FlatPlannerView(w, L0)
    try:
        r = pl.play(b, chess.Move.from_uci(uci))
        ok, why = bool(r.ok), (r.phase, r.why)
        touches = {k: v for k, v in r.touches.items() if v > 0}
    except Exception as e:                                # a planner Fail on the flat control is the point
        ok, why, touches = False, ("exception", repr(e)[:120]), {}
    _watch(mos[1].srv, final=True)                        # the end of the play: everything at rest
    p = w.pos(name)
    tgt = L.square_xy(uci[2:])
    import gc
    gc.collect()                                          # a world is ~300 MB and is not freed without it (sim-tests' leak audit)
    if not ok:
        print(f"--- planner log tail ({kind} {uci} aware={aware}) ---\n" + "\n".join(l[:220] for l in logs[-30:]))
    return dict(lost_events=len(mos[1].piece_lost_events), below=below, press_mm={k: round(v, 1) for k, v in press.items()}, ok=ok, why=why, err_mm=float(np.linalg.norm(p[:2] - tgt) * 1000), dz_mm=float((p[2] - L.top_at(p[:2])) * 1000), tilt=float(w.tilt_deg(name)), touches=touches), w, mos


@pytest.mark.parametrize("uci", ["g1f3", "d2d4", "f2f4"])        # d4 and f4 were strict xfails naming #239 until the stiffer board contact (#253): they now pass with no press depth
def test_flat_board_baseline_executes(uci):
    """The gate for the contrast below: the move executes on a FLAT board with this arm, layout and seed."""
    res, w, mos = _play("flat", uci, aware=True)
    print(f"FLAT    {uci}: {res}")
    assert not res["below"], res["below"]
    assert res["ok"], res["why"]


@pytest.mark.parametrize("uci", MOVES)
@pytest.mark.parametrize("kind", ["ridge", "rollup"])
def test_aware_planner_seats_the_piece_on_the_surface(kind, uci):
    res, w, mos = _play(kind, uci, aware=True)
    print(f"AWARE   {kind:6s} {uci}: {res}")
    assert not res["below"], f"a piece went through the board: {res['below']}"
    assert res["lost_events"] == 0, "PIECE_LOST fired in a run that should not drop anything"
    assert res["ok"], res["why"]
    assert res["err_mm"] < 4.0 and abs(res["dz_mm"]) < 1.5 and res["tilt"] < 10.0, res
    assert not res["touches"], res["touches"]
    xy = w.L.square_xy(uci[:2])                          # the tilt ordering follows the normal: the first candidate is the one nearest the surface normal's tilt
    rad = xy - mos[1].kin.pan_xy
    pref = approach_tilt_deg(w.L.normal_at(xy), rad / np.linalg.norm(rad))
    first = mos[1].tilts_for(xy)[0]
    assert abs(first - pref) <= min(abs(t - pref) for t in mos[1].tilts) + 1e-9      # nearest the normal (the aligned tilt itself when the slope is 1 deg or more)


@pytest.mark.parametrize("uci", MOVES)
@pytest.mark.parametrize("kind", ["ridge", "rollup"])
def test_flat_planner_control(kind, uci):
    res, w, mos = _play(kind, uci, aware=False)
    aware, _, _ = _play(kind, uci, aware=True)
    print(f"CONTROL {kind:6s} {uci}: {res}\n  (aware: {aware})")
    worse = (not res["ok"]) or res["err_mm"] > aware["err_mm"] + 1.0 or abs(res["dz_mm"]) > abs(aware["dz_mm"]) + 0.8 or res["tilt"] > aware["tilt"] + 3.0 or bool(res["touches"])
    assert worse, (res, aware)
