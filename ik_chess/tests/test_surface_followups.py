"""Surface follow-ups: (1) approach tilt follows the square normal, (2) carry clearance uses the surface under each obstacle and the highest surface along the arc,
(3) the safety floor follows the surface. Pure numpy (no MuJoCo)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.carry import CARRY_MARGIN, arc_clears  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.surface import approach_tilt_deg, order_tilts, ridge_surface, rollup_surface  # noqa: E402

L0 = layout_for(0.0309, "short")


def test_approach_tilt_matches_the_normal_and_orders_the_candidates():
    rad = np.array([0.0, 1.0])                                     # the square is straight ahead of the pan axis (+y)
    assert approach_tilt_deg(np.array([0.0, 0.0, 1.0]), rad) == 0.0
    n = np.array([0.0, np.sin(np.deg2rad(6.0)), np.cos(np.deg2rad(6.0))])   # a surface whose normal leans away from the pan axis (+y): the approach axis is -normal
    t = approach_tilt_deg(n, rad)
    assert np.isclose(t, -6.0, atol=1e-6)                           # approach axis = -normal leans toward the pan axis ('+' leans away): tilt < 0
    tilts = (0, 8, -8, 15, -15)
    assert order_tilts(tilts, 0.0) == tilts                         # flat: the original order, bit-identical
    assert order_tilts(tilts, -6.0)[0] == -8                       # the standing candidate nearest the normal goes first
    assert order_tilts(tilts, -6.0, align=True)[0] == -6.0          # (experiment, off by default) the exact normal tilt first
    assert order_tilts(tilts, -20.0, align=True, max_tilt=15.0)[0] == -15       # never beyond the planner's tilt limit
    assert order_tilts(tilts, -0.5) == tilts                        # a negligible slope keeps the proven order


def test_carry_clearance_sits_on_the_surface_not_the_flat_plane():
    S = ridge_surface(L0, kink_deg=3.0)                             # far ranks rise ~ 6 mm
    xy = L0.square_xy("e8")
    h_obs = 0.030
    obstacles = [("p", xy, 0.006, h_obs)]
    base_top = L0.board_top
    rise = float(S.height(xy)) - base_top
    assert rise > 0.004
    z_base = base_top + h_obs + CARRY_MARGIN + 0.0015                     # clears the flat-plane top by margin + 1.5 mm
    arc = np.array([[xy[0] - 0.02, xy[1], z_base], [xy[0], xy[1], z_base], [xy[0] + 0.02, xy[1], z_base]])
    ok_flat, _ = arc_clears(arc, 0.0, base_top, 0.01, obstacles)
    ok_surf, slack = arc_clears(arc, 0.0, base_top, 0.01, obstacles, top_at=lambda p: float(S.height(np.asarray(p, float))))
    assert ok_flat and not ok_surf and slack < 0, (ok_flat, ok_surf, slack)   # the piece stands `rise` higher than the flat plane says


def test_arc_ground_is_the_highest_surface_under_the_arc():
    S = rollup_surface(L0, bow_mm=4.0, twist_mm=3.0, edge_curl_mm=3.0)
    a, b = L0.square_xy("a1"), L0.square_xy("h8")
    pts = np.linspace(a, b, 40)
    assert np.isclose(S.max_height(pts), np.max(S.height(pts)))
    assert S.max_height(pts) > L0.board_top + 0.001
    assert S.max_height(pts) <= S.top_max() + 1e-9


def test_safety_floor_follows_the_surface():
    from real.safety import Limits, floor_at
    S = ridge_surface(L0, kink_deg=3.0)
    lim = Limits(lo=np.zeros(6), hi=np.zeros(6), max_step=1.0, max_speed=1.0, ws_xy=(-1, 1, -1, 1), ws_z=(0, 1), z_floor=0.05)
    p_hi = np.append(L0.square_xy("e8"), 0.1)
    assert floor_at(lim, p_hi) == 0.05                              # no surface given: today's flat floor
    lim.floor_extra = lambda xy: float(S.residual(np.asarray(xy, float)))
    assert floor_at(lim, p_hi) > 0.05 + 0.004
    assert np.isclose(floor_at(lim, np.append(L0.center, 0.1)), 0.05, atol=1e-6)


def test_timelaw_tip_zone_reads_the_surface():
    from ik_chess.timelaw import HeldPiece, TIP_ZONE, tip_mask_of
    S = ridge_surface(L0, kink_deg=3.0)
    xy = L0.square_xy("e8")
    rise = float(S.height(xy)) - L0.board_top
    cog = np.array([[xy[0], xy[1], 0.0]])
    held = HeldPiece(mass=0.01, cog_local=np.zeros(3), r_base=0.006, h_cog=0.01, board_top=L0.board_top)
    z = L0.board_top + 0.01 + TIP_ZONE + 0.5 * rise            # base just above the flat tip zone, but inside it over the raised surface
    assert not tip_mask_of(held, [z - 0.01], cog)[0]          # flat: out of the zone
    held.top_at = S.height
    assert tip_mask_of(held, [z - 0.01], cog)[0]              # on the ridge the base is within TIP_ZONE of the surface


def test_setup_surface_reaches_the_layout():
    from real.boardlayout import default_board_model, layout_from_board_model
    S0 = rollup_surface(L0, bow_mm=3.0)
    setup = {"surface": {"order": 3, "coef": list(S0.coef), "plane_sigma": 0.0015, "tilt_sigma_deg": 0.5}}
    lay = layout_from_board_model(default_board_model(), "black", setup, "short")
    assert lay.surface is not None and not lay.surface.is_flat and lay.surface.plane_sigma == 0.0015
    assert np.isclose(lay.surface.square, lay.square) and np.allclose(lay.surface.center, lay.center)
    assert layout_from_board_model(default_board_model(), "black", {}, "short").surface is None


def test_piece_lost_is_the_jaw_closing_beyond_the_holding_angle():
    from ik_chess.motion import PIECE_LOST_MARGIN, piece_lost
    g_hold = 0.048                                                     # a pawn held at the stall angle (measured: jaw q 0.048 rad)
    assert not piece_lost(0.048, g_hold) and not piece_lost(0.048 - 0.5 * PIECE_LOST_MARGIN, g_hold)
    assert piece_lost(-0.175, g_hold)                                  # closed on nothing (the slipped pawn: grip q -0.175 at the place)
    assert not piece_lost(0.30, g_hold)                                # opening is not a loss


def test_piece_lost_monitor_only_logs_and_never_changes_the_motion():
    from ik_chess.motion import piece_lost_monitor

    class Srv:
        """Only the MEASURED jaw angle (d.qpos at rb['qadr'][5]) counts: q() is the commanded pose and does not move when the piece leaves the pads."""
        def __init__(self, q5):
            self.d = type("D", (), {"qpos": np.array([0, 0, 0, 0, 0, q5], float)})()
            self.rb = {"qadr": [0, 1, 2, 3, 4, 5]}

        def q(self):
            return [0, 0, 0, 0, 0, 0.048]                  # commanded: never reveals the loss

    logs, sink = [], []
    hook = piece_lost_monitor(0.048, logs.append, sink, held="w_P_3", kind="carry")
    assert hook(Srv(0.048)) is None and not logs                       # still holding: silent
    assert hook(Srv(-0.175)) is None                                   # lost: returns normally (no raise, no abort)
    assert len(logs) == 1 and "PIECE_LOST" in logs[0] and "motion unchanged" in logs[0] and sink == logs
    assert hook(Srv(-0.175)) is None and len(logs) == 1                # logged once


def test_piece_lost_monitor_raises_only_in_correct_mode():
    from ik_chess.motion import PieceLost, piece_lost_monitor

    class Srv:
        d = type("D", (), {"qpos": np.array([0, 0, 0, 0, 0, -0.175], float)})()
        rb = {"qadr": [0, 1, 2, 3, 4, 5]}

        def q(self):
            return [0, 0, 0, 0, 0, 0.048]

    hook = piece_lost_monitor(0.048, lambda m: None, None, held="w_P_3", kind="carry", raise_exc=True, tcp_xy=lambda: np.array([0.1, 0.4, 0.05]))
    with pytest.raises(PieceLost) as e:
        hook(Srv())
    assert np.allclose(e.value.xy, [0.1, 0.4])                          # where to look first: the TCP at the loss
    assert hook(Srv()) is None                                          # once
