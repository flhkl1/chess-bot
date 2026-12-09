"""Wrist-camera looks for a mount calibration: hover (the runner's own, collision-checked) over each square, then turn the gripper in place
to other headings (the runner's TCP jog: same point, vertical, new heading) and save a wrist frame + the measured joints at each.
Hover only, empty board. Without --execute: plans only (twin), nothing moves.   mount_looks.py SQ,SQ,... [--execute]"""
import sys, time, json
from pathlib import Path
import numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
import real.cli as C
import chess
squares = sys.argv[1].split(",")
execute = "--execute" in sys.argv
CFG = "/home/jack/Desktop/chess/yuan-closed-loop/ik_real_long.wristonly.json"
cap = {}
C.build_orig = C.build
def grab(a, need_arm=False):
    cap["a"] = a
    raise SystemExit(0)
C.build = grab
try:
    C.main(["probe", "--config", CFG, "--spots", squares[0], "--fen", "8/8/8/8/8/8/8/8 w - - 0 1"] + (["--execute"] if execute else ["--no-cameras"]))
except SystemExit:
    pass
s = C.build_orig(cap["a"])
tw = s.twin
board = chess.Board(None)
out = Path(s.rec.dir) if s.rec is not None else Path("/tmp/claude-1000/-home-jack-Desktop-chess/f7a97b5f-b4d2-4053-91ab-b5528837ff2a/scratchpad/mount_dry")
out.mkdir(parents=True, exist_ok=True)
looks = []
try:
    if not s.at_home():
        s.open_jaw_here()
    s.snap_home(board)
    s.go_ready(board)
    for sq in squares:
        xy = np.asarray(tw.L.square_xy(sq), float)
        q = s.q_now()
        hov = tw.plan_hover(board, ["probe"], q, 0.092, xy={"probe": xy})
        if not hov.ok:
            print(f"{sq}: no hover ({hov.why})"); continue
        s.execute(hov, lock=q[5])
        q = s.q_now() if execute else hov.traj[-1]
        p = np.asarray(tw.kin.fk(q[:5])[0], float)                 # the TCP where the hover left it (scene frame)
        tilt0, yaw0 = tw.kin.tilt_yaw_deg(q[:5])
        done = 0
        for dy in (0.0, 90.0, -90.0, 180.0):
            if done >= 3:
                break
            if dy:
                jog = tw.plan_tcp_jog(q, p, tilt=0.0, yaw=yaw0 + dy)
                if not jog.ok:
                    print(f"{sq}: heading {yaw0 + dy:.0f} not reachable ({getattr(jog, 'why', '')[:80]})"); continue
                s.execute(jog, lock=q[5])
                q = s.q_now() if execute else jog.traj[-1]
            rec = {"square": sq, "heading_deg": round(float(tw.kin.tilt_yaw_deg(q[:5])[1]), 1), "dyaw": dy}
            if execute:
                time.sleep(0.8)
                qm = np.median(np.array([s.q_now() for _ in range(5)]), 0)
                import cv2
                img = cv2.cvtColor(s.rig["wrist"].latest(), cv2.COLOR_RGB2BGR)
                name = f"mount_{sq}_{int(dy):+d}.png"
                cv2.imwrite(str(out / name), img)
                rec.update(q=qm.tolist(), image=name)
            looks.append(rec)
            done += 1
            print(f"{sq}: look at heading {rec['heading_deg']:.0f} deg (turn {dy:+.0f})", flush=True)
            (out / "mount_looks.json").write_text(json.dumps(looks, indent=1))
    s.finish(board)
finally:
    s.close()
print(f"{len(looks)} looks -> {out}")
