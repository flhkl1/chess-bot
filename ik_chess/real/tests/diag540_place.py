"""#540 DIAGNOSTIC (temporary, not part of the suite): decompose a single place's error in the e7e5 flow of test_camera_plan, per placement attempt.

Per attempt, in the jaw frame (j = closing axis, n = along the pad) and in mm:
  hold_*   after the grasp: the pawn's TRUE pose in the jaws minus the planner's BELIEVED hold pose (mo.hold_log: axial_used, trans, z, tilt)
  slip     at the end of the place column (before the release): true pawn xy - believed xy (believed = the gripper's ACTUAL pose x mo.rel): what the jaws let go of during the carry
  track    believed xy at that moment (actual gripper) - target square centre: what the servo's tracking + the plan's aim leave
  inj      true pawn xy - target (= slip + track), the number place_log calls err_in_jaws
  kick     the jaw opening's shift (place_log open_shift_mm), rel      = err_released_mm (after the release)
  err      MoveResult.err_mm, the number replan_for_placement judges
Variants (env DIAG540_CAM): full (default) | nobox (planner box off, camera mass/contacts kept) | none (no housing, no mass, no contacts).
Run: python -m pytest ik_chess/real/tests/diag540_place.py -q -s   (IK_SERVO=ff for the realistic servo)"""
import os

os.environ.setdefault("MUJOCO_GL", "osmesa")
import json

import chess
import numpy as np

from real.driver import MockDriver
import real.tests.test_session as T


def _cam_variant():
    v = os.environ.get("DIAG540_CAM", "full")
    if v == "full":
        return v
    import real.twin as rt
    orig = rt.layout_from_board_model

    def f(*a, **k):
        lay = orig(*a, **k)
        return lay.with_(wrist_geoms=()) if v == "nobox" else lay.with_(wrist_geoms=(), wrist_contacts=(), wrist_mass=())
    rt.layout_from_board_model = f
    return v


def test_diag_e7e5_place_decomposition():
    cam = _cam_variant()
    try:
        cpu = [l.split(':')[1].strip() for l in open('/proc/cpuinfo') if l.startswith('model name')][0]
    except Exception:      # noqa: BLE001
        cpu = '?'
    print('DIAG540 CPU', cpu)
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    tw = s.twin
    mo, w = tw.mo, tw.w
    seat0 = mo._seat
    cur = {}

    def seat(name, plan, target_xy, qs, _o=seat0):
        r = _o(name, plan, target_xy, qs)
        try:
            j = np.array([np.cos(plan["yaw"]), np.sin(plan["yaw"])])
            n = np.array([-j[1], j[0]])
            gb = mo.rb["gbody"]
            Tg = np.eye(4)
            Tg[:3, :3], Tg[:3, 3] = w.d.xmat[gb].reshape(3, 3), w.d.xpos[gb]
            bel = (Tg @ mo.rel)[:3, 3]
            true = w.pos(name)
            tgt = np.asarray(target_xy, float)[:2]
            sl, tr, inj = true[:2] - bel[:2], bel[:2] - tgt, true[:2] - tgt
            f = lambda v: [round(float(v @ j) * 1000, 2), round(float(v @ n) * 1000, 2)]
            q_act, q_cmd = np.asarray(mo.srv.q(), float)[:5], np.asarray(mo.srv.q_cmd, float)[:5]
            tcp_a, tcp_c = np.asarray(mo.kin.fk(q_act)[0], float), np.asarray(mo.kin.fk(q_cmd)[0], float)
            cur.update(slip_jn=f(sl), slip_z=round(float(true[2] - bel[2]) * 1000, 2), track_jn=f(tr), inj_jn=f(inj), inj_mm=round(float(np.linalg.norm(inj)) * 1000, 2),
                       servo_lag_tcp_jn=f((tcp_a - tcp_c)[:2]), servo_lag_tcp_z=round(float(tcp_a[2] - tcp_c[2]) * 1000, 2), yaw=round(float(np.degrees(plan["yaw"]))), tilt_plan=plan["tilt"])
        except Exception as ex:      # noqa: BLE001
            cur["diag_error"] = repr(ex)
        return r
    mo._seat = seat

    gh0 = mo.flush

    def go_home(*a, _o=gh0, **k):
        nm = mo._placed if getattr(mo, "_placed", None) and mo.held is None else None
        if nm is None or "inj_mm" not in cur or w.where.get(nm, ("",))[0] != "sq":
            return _o(*a, **k)
        tgt = np.asarray(w.L.square_xy("e5"), float)
        p0 = w.pos(nm)[:2].copy()
        ev = {}

        def hk(srv):
            d = float(np.linalg.norm(w.pos(nm)[:2] - p0)) * 1000
            if d > 0.2 and "first" not in ev:
                cs = []
                for i_ in range(w.d.ncon):
                    c_ = w.d.contact[i_]
                    b1, b2 = w.m.body(w.m.geom_bodyid[int(c_.geom1)]).name, w.m.body(w.m.geom_bodyid[int(c_.geom2)]).name
                    if nm in (b1, b2):
                        cs.append((w.m.geom(int(c_.geom1)).name or b1, w.m.geom(int(c_.geom2)).name or b2, round(float(c_.dist) * 1000, 2)))
                ev["first"] = dict(t=round(float(srv.t), 3), d_mm=round(d, 2), touches=bool(mo._robot_touches(nm)), contacts=cs[:6],
                                   tcp_z_mm=round(float(srv.d.site_xpos[mo.rb["site"]][2] - w.L.board_top) * 1000, 1), g=round(float(srv.q()[5]), 3))
        mo.srv.hooks.append(hk)
        try:
            r = _o(*a, **k)
        finally:
            mo.srv.hooks.remove(hk)
        cur.setdefault("flushes", []).append(dict(moved_mm=round(float(np.linalg.norm(w.pos(nm)[:2] - p0)) * 1000, 2), **ev))
        cur["err_before_go_home"] = round(float(np.linalg.norm(p0 - tgt)) * 1000, 2)
        return r
    mo.flush = go_home

    impl0 = tw._plan_move_impl
    rows = []

    def impl(b, m, q, off=None, _o=impl0):
        cur.clear()
        p = _o(b, m, q, off)
        pl = mo.place_log[-1] if mo.place_log else {}
        hl = mo.hold_log[-1] if getattr(mo, "hold_log", None) else {}
        rows.append(dict(cur, ok=bool(p.ok), err_mm=None if p.result is None else round(float(p.result.err_mm), 2), err_raw=None if p.result is None else float(p.result.err_mm),
                         hold={k: hl.get(k) for k in ("axial_used_mm", "trans_mm", "z_mm", "tilt_deg", "axial_gap_mm", "half_gap_mm")},
                         place={k: pl.get(k) for k in ("err_in_jaws_mm", "tilt_in_jaws", "open_shift_mm", "err_released_mm", "height_mm", "yaw_deg", "tcp_move_open_mm")}))
        return p
    tw._plan_move_impl = impl

    q0 = np.asarray(s.home, float).copy()
    plan = tw.plan_move(board, mv, q0, None)
    pawn = next(n for n in w.names if w.where.get(n) == ("sq", "e5"))
    xy_err = float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy("e5")))) * 1000
    print(f"DIAG540 cam={cam} servo={os.environ.get('IK_SERVO', 'stiff')} ok={plan.ok} final_err={xy_err:.2f} mm attempts={len(rows)}")
    for i, r in enumerate(rows, 1):
        print(f"DIAG540 attempt {i}: " + json.dumps(r))

    # reset-state check: attempt k of the retry sequence must equal the same attempt run on a FRESH session with the same avoid list (bit-identical).
    if len(rows) > 1 and os.environ.get("DIAG540_RESET", "1") == "1":
        for k in (1, 2):
            if k >= len(rows):
                break
            s2 = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
            t2 = s2.twin
            t2.mo.avoid_place_yaws = tuple(float(np.deg2rad(rows[j]["place"]["yaw_deg"])) for j in range(k))
            with t2._own_jaw_mu():
                p2 = t2._plan_move_impl(board, mv, np.asarray(s2.home, float).copy(), None)
            e2 = None if p2.result is None else float(p2.result.err_mm)
            print(f"DIAG540 RESET attempt {k + 1}: in-sequence err_mm={rows[k]['err_raw']!r} fresh-session err_mm={e2!r} diff={None if e2 is None or rows[k]['err_raw'] is None else e2 - rows[k]['err_raw']!r} yaw fresh={(t2.mo.place_log[-1:] or [{}])[-1].get('yaw_deg')}")


def test_diag_hold_belief():
    """One placement attempt of DIAG540_MOVE on DIAG540_FEN at jaw mu DIAG540_MU: what the planner BELIEVES about the piece in the jaws after the close (nominal radius vs the measured jaw gap), and where it lands."""
    from real.config import Config
    from real.safety import EStop
    from real.session import DRY, FULL, Session
    _cam_variant()
    fen = os.environ.get("DIAG540_FEN", T.AFTER_E4.fen().replace(" ", "_")).replace("_", " ")
    uci = os.environ.get("DIAG540_MOVE", "e7e5")
    mu = float(os.environ.get("DIAG540_MU", T.RIG_JAW_MU))
    cfg = Config(arm="long", setup=dict(T.TEAM_SET, jaw_mu=mu))
    mk = lambda mode, drv=None, **kw: Session(cfg, T.BM, mode, driver=drv, out=lambda *a: None, sleep=T.NOSLEEP, estop=EStop(use_keyboard=False, use_signal=False), **kw)
    s0 = mk(DRY)
    s = mk(FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = chess.Board(fen), chess.Move.from_uci(uci)
    tw = s.twin
    mo, w = tw.mo, tw.w
    print("DIAG540 WRIST", len(w.L.wrist_geoms), w.L.wrist_mass, len(w.L.wrist_contacts))
    with tw._own_jaw_mu():
        p = tw._plan_move_impl(board, mv, np.asarray(s.home, float).copy(), None)
    hl = mo.hold_log[-1] if mo.hold_log else {}
    pl = mo.place_log[-1] if mo.place_log else {}
    print("DIAG540 HOLD " + json.dumps(dict(move=uci, mu=mu, gap_types=os.environ.get("IK_HOLD_GAP_TYPES", "default"), ok=bool(p.ok), why=getattr(p, "why", ""), typ=hl.get("typ"), axial_nominal=hl.get("axial_nominal_mm"), axial_gap=hl.get("axial_gap_mm"),
                                          axial_used=hl.get("axial_used_mm"), trans=hl.get("trans_mm"), z=hl.get("z_mm"), tilt=hl.get("tilt_deg"), err_mm=None if p.result is None else round(float(p.result.err_mm), 2),
                                          err_in_jaws=pl.get("err_in_jaws_mm"), kick=pl.get("open_shift_mm"), yaw=pl.get("yaw_deg"))))
