"""Calibrate the wrist aim (ik_chess/real/match/wrist_aim.py) on a pawn the human sets between the open jaws (2026-12-05).

The arm lowers its open jaws to where it grasps a pawn on --square and holds. The human sets the pawn between the jaws and presses Enter;
the jaw closes (the grasp check judges it: does a pawn put right there get held?) and opens again, which leaves the pawn pressed against
the fixed pad: exactly where a grasp holds it, PUSH_MARGIN closer to the fixed pad than the planned centre. The arm then backs up its own
descent to the hover, stopping on the way; at every stop the wrist look measures the pawn. What a look reads minus where the pawn is
(known: the arm put its jaws around it) is the look's bias: at the hover it is the correction the match's wrist aim needs.
The bias is kept in the jaw's frame (along the closing axis, across it), as the camera rides on the gripper: calib/wrist_aim_<arm>.json.

    printf '\n' > FIFO      (the Enter, when the pawn stands between the jaws)
    scripts/long_arm/ik_py.sh scripts/long_arm/look_calib.py --config calib/ik_real_long.json --execute --square d4 < FIFO
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401

import chess  # noqa: E402
import numpy as np  # noqa: E402

from real import fastmove as FM  # noqa: E402
from real.cli import build, common  # noqa: E402
from real.match.hands import FastHands  # noqa: E402
from real.match.wrist_aim import save_look  # noqa: E402
from real.safety import SafetyAbort  # noqa: E402
from real.twin import Plan  # noqa: E402

ap = argparse.ArgumentParser()
common(ap)
ap.add_argument("--square", default="d4")
ap.add_argument("--stops", type=int, default=4, help="looks on the way up from the grasp to the hover (the grasp and the hover included)")
a = ap.parse_args()
s = build(a)
try:
    hands = FastHands(s, wrist_look="raw")                       # the look without any saved bias: this measures it
    if hands.look is None:
        sys.exit("no wrist aim in this session (needs --execute, the wrist camera and the hand-eye)")
    tw, L, sq = s.twin, s.twin.L, a.square
    b = chess.Board(None)
    b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PAWN, chess.BLACK))
    b.turn = chess.BLACK
    hands.rest(b)
    to = next(chess.square_name(t) for t in chess.SQUARES if chess.square_distance(t, chess.parse_square(sq)) == 1)
    full = FM.plan(tw, b, chess.Move(chess.parse_square(sq), chess.parse_square(to)), hands.q_now(), s.cfg, q_end=hands.rest_q, cap_s=None)
    traj, kinds = np.asarray(full.traj), list(full.kinds)
    ck, g_hold, label = full.checkpoints[0]
    g = traj[:, 5]
    i = ck
    while i > 0 and abs(g[i - 1] - g[i]) < 1e-9:
        i -= 1
    while i > 0 and g[i - 1] > g[i] + 1e-9:
        i -= 1                                                   # i: the last tick before the close (the jaws open at the grasp)
    i_h = next(k for k, kd in enumerate(kinds) if kd == "approach")
    s.execute(Plan(f"look calib {sq}", traj[:i + 1], full.dt, checkpoints=[], kinds=kinds[:i + 1]))
    q_g = traj[i].copy()
    name = tw.player.sq2name[sq]
    c = np.asarray(L.square_xy(sq), float)
    p, _, _ = tw.kin.tilt_yaw(q_g[:5])
    jh = (np.asarray(p[:2], float) - c) / np.linalg.norm(np.asarray(p[:2], float) - c)     # towards the fixed pad (the TCP is its face)
    held = c + FM.PUSH_MARGIN * jh
    print(f"CALIB: the jaws are open at the grasp of a pawn on {sq}. Set the black pawn on the board between the two jaws, centred, "
          f"not touching the arm, hands away, then Enter.", flush=True)
    sys.stdin.readline()
    out, rows = (s.rec.dir if s.rec else Path("runs")) / "look_calib", []
    cam = s.rig["wrist"]

    def look(tag):
        time.sleep(0.4)
        img, q = cam.latest(), hands.q_now()
        xy, info = hands.look.locate(img, q[:5], held, "p", max_mm=25.0)
        T = hands.look.cam_pose(q[:5])
        save_look(out / f"{len(rows):02d}_{tag}.jpg", hands.look.annotate(img, T, held, xy, info))
        r = dict(tag=tag, cam_z_mm=round(float(T[2, 3]) * 1000, 1), found=xy is not None, info=info, q=[round(float(v), 4) for v in q])
        if xy is not None:
            d = np.asarray(xy, float) - held
            jj = hands.look.jaw_dir(q[:5])                       # the frame WristAim corrects in
            r.update(bias_mm=[round(float(v) * 1000, 2) for v in d], along_mm=round(float(d @ jj) * 1000, 2),
                     across_mm=round(float(d @ np.array([-jj[1], jj[0]])) * 1000, 2))
        rows.append(r)
        print(f"  look {tag}: camera {r['cam_z_mm']:.0f} mm up; " + (f"bias {r['bias_mm']} mm (along the closing axis {r['along_mm']:+.1f}, "
              f"across {r['across_mm']:+.1f})" if xy is not None else f"no pawn: {info.get('why')}"), flush=True)

    look("placed")
    try:                                                         # the close and the hold, with the grasp check
        s.execute(Plan(f"look calib close {sq}", traj[i:ck + 1], full.dt, checkpoints=[(ck - i, g_hold, label)], kinds=kinds[i:ck + 1]))
        held_ok = True
    except SafetyAbort as e:
        held_ok = False
        print(f"  the grasp check on the placed pawn: {e}", flush=True)
    q_now = hands.q_now()
    g_open = traj[i, 5]
    n = max(2, int(0.5 / full.dt))
    s.execute(Plan("look calib open", np.array([np.r_[q_now[:5], gg] for gg in np.linspace(q_now[5], g_open, n)]), full.dt, checkpoints=[],
                   kinds=["approach"] * n))
    look("grasp")
    path = traj[i_h:i + 1][::-1]                                 # the descent, backwards: from the grasp up to the hover
    for k in np.linspace(0, len(path) - 1, a.stops)[1:].round().astype(int):
        s.execute(FM.transit(tw, b, hands.q_now(), np.r_[path[k][:5], g_open], ignore=[sq]))
        look("hover" if k == len(path) - 1 else f"up{k}")
    hover = rows[-1]
    res = dict(square=sq, date=time.strftime("%Y-%m-%d %H:%M"), held_by_grasp_check=held_ok, held_mm=[round(float(v) * 1000, 2) for v in held],
               jaw_dir=[round(float(v), 4) for v in jh], looks=rows,
               hover_along_mm=hover.get("along_mm"), hover_across_mm=hover.get("across_mm"),
               how="scripts/long_arm/look_calib.py: pawn set between the open jaws, closed and opened (pressed to the fixed pad), looks on the way up")
    (out / "look_calib.json").write_text(json.dumps(res, indent=1, default=str) + "\n")
    if hover.get("found"):
        p = Path(f"calib/wrist_aim_{s.cfg.arm}.json")
        old = json.loads(p.read_text()) if p.exists() else {"samples": []}
        old["samples"].append({k: res[k] for k in ("square", "date", "hover_along_mm", "hover_across_mm", "held_by_grasp_check")})
        old["along_mm"] = round(float(np.median([x["hover_along_mm"] for x in old["samples"]])), 2)
        old["across_mm"] = round(float(np.median([x["hover_across_mm"] for x in old["samples"]])), 2)
        old["note"] = ("wrist look bias at the hover, in the jaw frame (along = towards the fixed pad, across = 90 deg anticlockwise from it), "
                       "median of the samples; WristAim subtracts it")
        p.write_text(json.dumps(old, indent=1) + "\n")
        print(f"CALIB: saved {p}: along {old['along_mm']:+.1f} mm, across {old['across_mm']:+.1f} mm ({len(old['samples'])} sample(s))")
    s.execute(FM.transit(tw, b, hands.q_now(), hands.rest_q, ignore=[sq]))
finally:
    s.close()
