"""TOUCH VERIFICATION and REFINEMENT of the board model (#37 follow-up).

The arm (slow mode, one small straight move at a time) hovers `hover_mm` above 2-3 board corners; the operator looks
and either confirms or jogs (x+0.5, y-1, z-0.5 ... in mm). The measured TCP (FK of the measured joints) at every
confirmation gives the touch; `boardlayout.refine_board_model` then fits x, y, yaw and height of the board model.
Nothing moves unless the session has a driver; with none (dry-run) the same loop runs on the twin only.
Run it on an EMPTY board, jaw closed. TCP z = fingertip + TIP_BELOW_TCP."""
from __future__ import annotations

import re

import numpy as np

from .boardlayout import refine_board_model

TIP_BELOW_TCP = 0.006        # m: the closed jaw tip hangs about 6 mm below the planner's TCP (ik_chess/motion.py)
APPROACH_ABOVE = 0.04
JOG = re.compile(r"^([xyz])\s*([+-]?\d+(?:\.\d+)?)$")


def goto(sess, xyz, label):
    plan = sess.twin.plan_tcp_jog(sess.q_now(), xyz)
    sess.execute(plan)
    return plan


def touch_verify(sess, targets=("a1", "h8", "h1"), hover_mm=1.5, max_jog_mm=15.0, max_step_mm=5.0):
    """-> (refined BoardModel | None, report dict). Raises nothing on 'abort': returns (None, {...})."""
    bm = sess.bm
    touches, jogged = {}, {}
    import chess
    empty = chess.Board(None)                 # the touch runs on an EMPTY board: with the default start position the planner saw a rook under the a1 touch and refused every way home
    sess.go_ready(empty)
    for name in targets:
        p = (np.array(bm.corners_mm[name]) if name in bm.corners_mm else bm.square_center(name)) / 1000.0
        tgt = np.array([p[0], p[1], p[2] + TIP_BELOW_TCP + hover_mm / 1000.0])
        sess.out(f"touch {name}: moving above it (slow)...")
        goto(sess, tgt + [0, 0, APPROACH_ABOVE], f"above {name}")
        goto(sess, tgt, f"hover {name}")
        total = np.zeros(3)
        while True:
            cmd = sess.input(f"  {name}: Enter = the jaw tip is on the corner | x+0.5 y-1 z-0.5 (mm) | skip | abort > ").strip().lower()
            if cmd in ("abort", "a"):
                goto(sess, tgt + [0, 0, APPROACH_ABOVE], "retreat")
                return None, {"aborted": True, "touches": {k: v.tolist() for k, v in touches.items()}}
            if cmd == "skip":
                break
            toks = [t for t in re.split(r"[\s,;]+", cmd) if t]
            ms = [JOG.match(t) for t in toks]
            m = ms[0] if toks and all(ms) else None
            if m:
                d = np.zeros(3)
                for mm_ in ms:                                     # several nudges on one line: "x+2 y+1 z+0"
                    d["xyz".index(mm_.group(1))] += float(mm_.group(2)) / 1000.0
                if np.abs(d).max() * 1000 > max_step_mm:
                    sess.out(f"  at most {max_step_mm} mm per command")
                    continue
                if (total + d)[2] * 1000 < -(hover_mm - 0.5):
                    sess.out("  refusing to go lower than 0.5 mm above the surface (the board is solid): z limit reached")
                    continue
                if np.abs(total + d).max() * 1000 > max_jog_mm:
                    sess.out(f"  that is more than {max_jog_mm} mm from the model: re-check the board model first")
                    continue
                total += d
                tgt = tgt + d
                goto(sess, tgt, "jog")
                continue
            if cmd == "":
                q = sess.q_now()
                touches[name] = sess.twin.tcp_of(q[:5]) * 1000.0
                jogged[name] = (total * 1000).round(2).tolist()
                sess.out(f"  {name}: recorded {np.round(touches[name], 1).tolist()} mm (jogged {jogged[name]})")
                break
            sess.out("  ?")
        goto(sess, tgt + [0, 0, APPROACH_ABOVE], f"lift {name}")
    if len(touches) < 2:
        return None, {"error": "need at least 2 touches", "touches": {k: v.tolist() for k, v in touches.items()}}
    new, rep = refine_board_model(bm, touches, hover_mm=TIP_BELOW_TCP * 1000 + hover_mm)
    rep["jogs_mm"] = jogged
    sess.out(f"refinement: shift {rep['shift_mm']} mm, yaw {rep['yaw_deg']:.2f} deg, dz {rep['dz_mm']:.2f} mm, "
             f"residuals {rep['residuals_mm']}, scale {rep['scale_ratio']:.4f} -> {'OK' if rep['ok'] else 'CHECK THE TOUCHES'}")
    return new, rep
