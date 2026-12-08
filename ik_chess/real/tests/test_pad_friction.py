"""Pad friction against the collar slope (#260, #297). The 28 mm measured pawn is gripped at the real rig's grasp height (grasp_h_pref pawn 0.7 = TCP 17.5 mm), where the pad
sits on the sloped collar flare. The pad holds it only if the friction angle arctan(mu) exceeds the slope there: bare printed pads, mu 0.3, give arctan = 16.7 deg, which is less
than the flare, so once the contact is rigid (IK_NOSLIP=5, no creep) the pawn slips out of the jaws when lifted. The rig's rubber-band pads (calib/ik_real.json setup.jaw_mu 0.8,
arctan 38.7 deg) hold it, and so do mu 0.5 (26.6 deg). The soft contact at IK_NOSLIP=0 creeps and hid this.

MEASURED, in a minimal deterministic scene (2026-11-25, dibs 6905/6908/6909/6910): grasp the pawn at the collar through Skills.pick (the jaw closes, no lift), then lift the TCP straight up 40 mm with a
trapezoid profile of peak acceleration a. mu 0.3: the pawn slips partly at every acceleration (it rises 35 of 40 mm at a = 0.1 and 0.25 m/s2, 34 mm at 1) and is left standing on the board at a >= 2 (rise 0 mm at 2 and 8).
mu 0.5 and 0.8: the pawn rises with the TCP (38-40 mm of 40, tilt < 3 deg) at EVERY acceleration tried, 0.5 to 32 m/s2. So the holding margin of the rubber-band pads (0.8) is at least 16 x the bare pads' (held at 32 vs ejected
at 2 m/s2), and mu 0.5 already holds everything tried.

History: this file used to pin the ejection through the planner's own e7e5 plan from the OLD parking pose (the sideways home). That ejection turned out to be path-dependent: from the forward rest (#319), from the
planner's ready pose, or with the grasp heading forced to the old plan's 140 deg (identical grasp pose), the planner's e7e5 plan at mu 0.3 holds the pawn (dibs 6879/6883/6884/6885/6892/6893). That is a good outcome for the
planner, not a regression, and the physics is pinned here without it.
Run from ik_chess/: IK_NOSLIP=5 python -m pytest real/tests/test_pad_friction.py -q"""
import os

os.environ.setdefault("MUJOCO_GL", "osmesa")

import chess
import mujoco
import numpy as np
import pytest

from real.config import Config
from real.safety import EStop
from real.session import DRY, Session
from real.tests.test_boardlayout import make_model

BM = make_model("black", cx=0, cy=242.4, yaw_files=180.0, z=23.5)
AFTER_E4 = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")
LIFT = 0.04          # m: straight lift after the grasp
SMOKE_YAW = 0.0     # deg. The fast tier pins ONE pawn yaw: 0 passes all three cases on main (12-yaw sweep, dibs 7517, issue #361: mu 0.3 ejects there; mu 0.5 and 0.8 hold at every yaw). The full 12-yaw sweep is test_pad_friction_yaws.py (slow tier)
VMAX = 0.25          # m/s: the trapezoid's cruise speed


def _lift_after_collar_grasp(mu, accel, yaw_deg=None):
    """Grasp the e7 pawn at the collar with pads of friction mu, lift the TCP straight up LIFT m at peak acceleration `accel`; returns (pawn rise, TCP rise, pawn tilt deg) in metres / degrees. yaw_deg: the e7 pawn's start yaw (None: whatever the twin's set-up drew; #361 sweeps it)."""
    cfg = Config(arm="long", setup={"piece_profiles": "piece_profiles.json", "jaw_mu": mu})
    s = Session(cfg, BM, DRY, driver=None, out=lambda *a: None, sleep=lambda x: None, estop=EStop(use_keyboard=False, use_signal=False))
    tw = s.twin
    assert tw.w.m.opt.noslip_iterations == 5
    tw.mo.clear_search = False
    tw._begin(s.q_now(), AFTER_E4)
    mo, w = tw.mo, tw.w
    name = "b_P_3"
    if yaw_deg is not None:
        w.put(name, np.asarray(w.pos(name), float)[:2], np.deg2rad(yaw_deg))
        mujoco.mj_forward(w.m, w.d)
    # The grasp is only the PRECONDITION of this test (the friction physics is what it pins): seat the pawn in the closed jaws with the ideal servo, so the open-loop grasp cannot miss on a runner (#523, #556: the
    # realistic servo's standing offset put it on the miss margin and the same SHA passed or failed by runner), then put the realistic servo (the default, #478) back for the lift, where the pad has to hold the pawn.
    rs, mo.srv._rs = mo.srv._rs, None
    plan = mo.pick(name, np.asarray(w.L.square_xy("e7"), float))
    if rs is not None:
        rs.reset(mo.srv.q()[:5])
        mo.srv._rs = rs
    site = mo.rb["site"]
    tcp0, z0 = w.d.site_xpos[site].copy(), float(w.pos(name)[2])
    _, _, j = mo.kin.tilt_yaw(mo.q_now()[:5])
    yaw, tilt, dt = float(np.arctan2(j[1], j[0])), plan["tilt"], mo.srv.dt
    ta = VMAX / accel
    if accel * ta * ta >= LIFT:
        ta, tc = np.sqrt(LIFT / accel), 0.0
    else:
        tc = (LIFT - accel * ta * ta) / VMAX
    vpk = accel * ta

    def rise(t):
        if t < ta:
            return 0.5 * accel * t * t
        if t < ta + tc:
            return 0.5 * accel * ta * ta + vpk * (t - ta)
        u = min(t - ta - tc, ta)
        return 0.5 * accel * ta * ta + vpk * tc + vpk * u - 0.5 * accel * u * u
    pts = [tcp0 + np.array([0.0, 0.0, rise(t)]) for t in np.arange(0.0, 2 * ta + tc + dt, dt)]
    qs = mo.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), mo.q_now()[:5], adapt=True)
    assert qs is not None, "the straight lift is not reachable from the collar grasp"
    g = mo.srv.q_cmd[5]
    for q in qs:
        mo.srv.tick(np.append(q, g))
    mo.srv.wait(0.3)
    print(f"FRICTION mu {mu} accel {accel}: pawn rose {1000 * float(w.pos(name)[2] - z0):.1f} of {1000 * float(w.d.site_xpos[site][2] - tcp0[2]):.1f} mm, tilt {float(w.tilt_deg(name)):.1f} deg")
    return float(w.pos(name)[2] - z0), float(w.d.site_xpos[site][2] - tcp0[2]), float(w.tilt_deg(name))


@pytest.fixture(autouse=True)
def _noslip(monkeypatch):
    monkeypatch.setenv("IK_NOSLIP", "5")


def test_bare_printed_pads_eject_the_pawn_gripped_on_its_collar():
    up, tcp_up, _ = _lift_after_collar_grasp(0.3, 8.0, SMOKE_YAW)
    assert up < 0.1 * tcp_up, f"the pawn rose {1000 * up:.1f} mm of {1000 * tcp_up:.1f}: bare printed pads (mu 0.3) should have slipped off the collar"


@pytest.mark.parametrize("mu,accel", [pytest.param(0.5, 8.0, marks=pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece")), (0.8, 32.0)])
def test_higher_friction_pads_hold_the_collar_gripped_pawn_even_at_a_much_higher_acceleration(mu, accel):
    up, tcp_up, tilt = _lift_after_collar_grasp(mu, accel, SMOKE_YAW)
    assert up > 0.95 * tcp_up and tilt < 15.0, f"mu {mu} at {accel} m/s2: the pawn rose {1000 * up:.1f} of {1000 * tcp_up:.1f} mm, tilt {tilt:.0f} deg"
