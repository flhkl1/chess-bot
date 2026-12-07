"""Wrist-camera looks for a camera-mount + kinematics calibration (2026-12-07 overnight, #542). HOVER ONLY, empty board.

For each square: the runner's own hover (collision-checked) at each height, then the gripper turned in place (the runner's TCP jog: same point,
vertical, new heading; headings in RADIANS, see Kin.tilt_yaw_deg) to up to three headings (0, +90, -90 deg from the hover's; never 180: the
wrist camera cable). At each: settle, one wrist frame + the measured joints. Frames and looks.json go to the run folder (runs/<time>/).

Run from the rig's checkout (the runner, calib and the corrected board model live there):
  cd ~/Desktop/chess/chess-bot-long-arm
  python .../cal_looks.py --squares e4 --heights 92,130 [--execute] [--slow]
Without --execute the twin plans everything and nothing moves."""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa: F401
import real.cli as C
import chess

ap = argparse.ArgumentParser()
ap.add_argument("--squares", required=True)
ap.add_argument("--heights", default="92,130", help="TCP hover heights above the board model's top, mm")
ap.add_argument("--turns", default="0,90,-90", help="heading turns in place, deg")
ap.add_argument("--config", default="/home/jack/Desktop/chess/yuan-closed-loop/ik_real_long.wristonly.json")
ap.add_argument("--execute", action="store_true")
ap.add_argument("--slow", action="store_true")
ap.add_argument("--settle", type=float, default=0.8)
ap.add_argument("--fen", default="8/8/8/8/8/8/8/8 w - - 0 1", help="the board as it stands (the planner keeps clear of these pieces)")
a = ap.parse_args()
squares = a.squares.split(","); heights = [float(v) / 1000 for v in a.heights.split(",")]; turns = [float(v) for v in a.turns.split(",")]

cap = {}
build = C.build
def grab(args, need_arm=False):
    cap["a"] = args
    raise SystemExit(0)
C.build = grab
try:
    C.main(["probe", "--config", a.config, "--spots", squares[0], "--fen", a.fen]
           + (["--execute"] if a.execute else ["--no-cameras"]) + (["--slow"] if a.slow else []))
except SystemExit:
    pass
C.build = build
s = build(cap["a"])
tw = s.twin
board = chess.Board(a.fen)
out = Path(s.rec.dir) if s.rec is not None else Path("/tmp/cal_looks_dry")
out.mkdir(parents=True, exist_ok=True)
looks, status = [], "ok"
try:
    if not s.at_home():
        s.open_jaw_here()
    s.snap_home(board)
    s.go_ready(board)
    for sq in squares:
        xy = np.asarray(tw.L.square_xy(sq), float)
        for h in heights:
            q = s.q_now()
            hov = tw.plan_hover(board, ["probe"], q, h, xy={"probe": xy})
            if not hov.ok:
                print(f"{sq}@{h*1000:.0f}: no hover ({hov.why})", flush=True)
                continue
            s.execute(hov, lock=q[5])
            q = s.q_now() if a.execute else hov.traj[-1]
            p = np.asarray(tw.kin.fk(q[:5])[0], float)
            yaw0 = tw.kin.tilt_yaw_deg(q[:5])[1]                    # rad
            for dy in turns:
                if dy:
                    jog = tw.plan_tcp_jog(q, p, tilt=0.0, yaw=yaw0 + np.radians(dy))
                    if not jog.ok:
                        print(f"{sq}@{h*1000:.0f}: turn {dy:+.0f} not reachable", flush=True)
                        continue
                    s.execute(jog, lock=q[5])
                    q = s.q_now() if a.execute else jog.traj[-1]
                tilt, yaw = tw.kin.tilt_yaw_deg(q[:5])
                rec = {"square": sq, "height_mm": round(h * 1000), "turn_deg": dy, "heading_deg": round(float(np.degrees(yaw)), 1), "tilt_deg": round(float(tilt), 1)}
                if a.execute:
                    time.sleep(a.settle)
                    qm = np.median(np.array([s.q_now() for _ in range(5)]), 0)
                    import cv2
                    name = f"look_{sq}_{rec['height_mm']}_{int(dy):+d}.png"
                    cv2.imwrite(str(out / name), cv2.cvtColor(s.rig["wrist"].latest(), cv2.COLOR_RGB2BGR))
                    rec.update(q=qm.tolist(), image=name, t=round(time.time(), 2))
                looks.append(rec)
                (out / "looks.json").write_text(json.dumps(looks, indent=1))
                print(f"{sq}@{rec['height_mm']}: look, heading {rec['heading_deg']:.0f} deg (turn {dy:+.0f}), tilt {rec['tilt_deg']:.1f}", flush=True)
    s.finish(board)
except Exception as e:  # noqa: BLE001
    status = f"{type(e).__name__}: {e}"
    raise
finally:
    (out / "looks_status.json").write_text(json.dumps({"status": status, "n": len(looks), "squares": squares}))
    s.close()
print(f"LOOKS {len(looks)} -> {out}")
