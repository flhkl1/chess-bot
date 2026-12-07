"""One pick-and-place with the fast mover (main 2026-12-06): the lone piece the overhead camera sees -> TARGET, aimed at its position
triangulated from the overhead AND side cameras with Yuan's PiecePose v1 (calib/main42/yuan2.py); WRIST_LOOK=0 turns the wrist look off.
Reuses the pawn tour's pick code (retries +-5 mm on a miss) and reports where the pawn landed. usage: pickplace.py TARGET [run.py args]"""
import os, sys, runpy, chess, numpy as np
sys.path.insert(0, "ik_chess")
TARGET = sys.argv.pop(1)
import real.match.tour as T
import real.match.hands as H
_init = H.FastHands.__init__
WL = os.environ.get("WRIST_LOOK", "1") != "0"           # WRIST_LOOK=0: aim at the overhead camera's position only (main 2026-12-06)
def init(self, session, rest_q=None, landing=None, out=print, wrist_look=True):
    _init(self, session, rest_q=rest_q, landing=landing, out=out, wrist_look=WL)
H.FastHands.__init__ = init
def one(s, hands, eyes, out=print, **kw):
    L = s.twin.L
    read = eyes.read(); cur, o = T.lone(read, L)
    colour = chess.WHITE if o.white else chess.BLACK
    if TRI:
        xr = np.asarray(o.xy if o.xy is not None else L.square_xy(cur), float)
        t = two(s, xr, ("P" if o.white else "p"), out, "calib/main42/pp_pick")
        if t is None:
            out("RESULT: STOPPED (no trustworthy two-camera position; nothing moved)"); return []
        aim = np.asarray(t["aim"], float) / 1000.0; dd = aim - xr
        out(f"pawn on {cur}: overhead reader ({xr[0] * 1000:.1f}, {xr[1] * 1000:.1f}) mm, two cameras ({aim[0] * 1000:.1f}, {aim[1] * 1000:.1f}) mm: "
            f"{np.hypot(*dd) * 1000:.1f} mm apart; aiming at the TWO-CAMERA position")
        if np.hypot(*dd) > 0.010:
            out("RESULT: STOPPED (the overhead reader and the two cameras disagree by over 10 mm; nothing moved)"); return []
        read = T.shifted(read, cur, float(dd[0]), float(dd[1]), L)
    if DRY:
        out("RESULT: DRY RUN (measured only; nothing moved)"); return []
    out(f"pick and place: a {'white' if o.white else 'black'} pawn on {cur} -> {TARGET}")
    b = T._pawn_board(cur, colour); mv = chess.Move(chess.parse_square(cur), chess.parse_square(TARGET))
    played = hands.play(b, mv, read)
    for dx, dy in T.FEEL_MM:
        if not played.missed:
            break
        out(f"  missed: feeling {dx:+d}, {dy:+d} mm"); played = hands.play(b, mv, T.shifted(eyes.read(), cur, dx / 1000.0, dy / 1000.0, L))
    if not played.done:
        out(f"RESULT: FAILED ({played.why})"); return []
    read = eyes.read(); landed, o2 = T.lone(read, L)
    c = np.asarray(L.square_xy(TARGET), float); xy = np.asarray(o2.xy if o2.xy is not None else c, float); err = (xy - c) * 1000.0
    out(f"RESULT: the pawn stands on {landed}, {np.hypot(*err):.1f} mm from {TARGET}'s centre (x {err[0]:+.1f}, y {err[1]:+.1f} mm); "
        f"plan {played.plan_s:.2f} s, motion {played.motion_s:.1f} s")
    if TRI:
        t2 = two(s, xy, ("P" if o2.white else "p"), out, "calib/main42/pp_land")
        if t2 is not None and "offset_mm" in t2["res"]:
            fx, ry = t2["res"]["offset_mm"]
            out(f"RESULT (two cameras): the pawn stands on {t2['res']['square']}, {np.hypot(fx, ry):.1f} mm from its centre "
                f"({fx:+.1f} mm along the files, {ry:+.1f} mm along the ranks)")
    return []

TRI = os.environ.get("TRI", "1") != "0"                  # aim from BOTH cameras (main 2026-12-06)
DRY = os.environ.get("DRYRUN", "0") == "1"               # measure and print, never move
GRIP_MM = 22.0                                            # the axis point to aim at: the grip height on the pawn
def two(s, prior_m, letter, out=print, save=None):
    """Yuan's PiecePose v1 in the overhead AND side views (white-balanced), triangulated (calib/main42/yuan2.py), with the gates:
    both base rays meet within 3 mm, the base on the board (-6..+8 mm), the pawn upright (top within 12 mm of the base)."""
    import time, cv2
    sys.path.insert(0, "calib/main42")
    import yuan2
    frames = {}
    for name in ("overhead", "diagonal"):
        cam = s.rig.get(name)
        if cam is None:
            out(f"  two cameras: no {name} camera in this session"); return None
        fr = []
        for _ in range(6):
            fr.append(cam.latest().astype(np.float32)); time.sleep(0.07)
        frames[name] = cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR)
        if save:
            cv2.imwrite(f"{save}_{name}_frame.png", frames[name])
    r = yuan2.two_view(frames, s.cfg.board_model, (prior_m[0] * 1000.0, prior_m[1] * 1000.0), want=letter, out=out, save=save)
    if r is None:
        return None
    if r["gap_base"] > 3.0 or not (-6.0 <= r["h_base"] <= 8.0) or r["lean_mm"] > 12.0:
        out(f"  two cameras rejected: rays miss by {r['gap_base']:.1f} mm, base {r['h_base']:+.1f} mm over the board, leaning {r['lean_mm']:.1f} mm")
        return None
    B, Tp = np.asarray(r["base"], float), np.asarray(r["top"], float)
    k = float(np.clip(GRIP_MM / max(r["h_top"] - r["h_base"], 1.0), 0.0, 1.0))
    return {"aim": (B + k * (Tp - B))[:2], "res": r}
T.run_tour = one
sys.argv = ["run.py", "tour", "--config", "calib/ik_real_long.json", "--execute"] + sys.argv[1:]
runpy.run_path("ik_chess/real/run.py", run_name="__main__")
