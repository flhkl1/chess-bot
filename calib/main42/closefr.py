"""Frames of all three cameras at the first grasp's close (jaws open at the grasp pose, then closed), and where the model puts the TCP
relative to the triangulated pawn. usage: closefr.py RUN PAWN_X PAWN_Y OUTDIR"""
import sys, json, subprocess, numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
run, px, py, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
subprocess.run(["mkdir", "-p", out])
rows = [json.loads(l) for l in open(run + "/joints.jsonl")]
cfg = Config.load("calib/ik_real_long.json"); tw = Twin(cfg, load_model(cfg.board_model))
bm = json.load(open(cfg.board_model)); o, n = np.array(bm["origin_mm"]), np.array(bm["normal"])
fd = np.array(bm["files_dir"]); fd = fd - (fd @ n) * n; fd /= np.linalg.norm(fd); rd = np.cross(n, fd)
k = 0; i = 0; segs = []
while i < len(rows):
    if rows[i]["phase"] == "close":
        j = i
        while j < len(rows) and rows[j]["phase"] == "close":
            j += 1
        segs.append((i, j - 1)); i = j
    else:
        i += 1
pawn = np.array([px, py, 0.0]); pawn[2] = o[2] - (n[0] * (px - o[0]) + n[1] * (py - o[1])) / n[2]
for a, (i0, i1) in enumerate(segs[:2]):
    r0 = rows[i0]
    for tag, key in (("cmd", "cmd"), ("meas", "meas")):
        p = tw.tcp_of(r0[key][:5]) * 1000.0; d = p - pawn
        print(f"grasp {a + 1} close start t={r0['t']:.2f}: TCP by FK({tag}) is {d @ fd:+.1f} mm along the files, {d @ rd:+.1f} along the ranks from the pawn axis, "
              f"{(p - o) @ n:.1f} mm over the board; jaw {np.degrees(r0[key][5]):+.1f} deg")
    print(f"   close end t={rows[i1]['t']:.2f}: jaw meas {np.degrees(rows[i1]['meas'][5]):+.1f} deg")
    for t, tag in ((r0["t"], "open"), (rows[i1]["t"], "closed")):
        for cam in ("wrist", "overhead", "diagonal"):
            import cv2
            cap = cv2.VideoCapture(f"{run}/{cam}.mp4"); cap.set(cv2.CAP_PROP_POS_MSEC, max(0.0, t) * 1000.0); ok, fr = cap.read(); cap.release()
            if ok:
                cv2.imwrite(f"{out}/g{a + 1}_{tag}_{cam}.jpg", fr)
print("frames:", sorted(subprocess.run(["ls", out], capture_output=True, text=True).stdout.split()))
