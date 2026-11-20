"""Side-by-side before | after clip, 1920x1080: each half a 960-wide 16:9 view letterboxed in black, outlined friction labels in the top bars,
both synced from a chosen frame (the king grasp), one soundtrack (the AFTER trace's effects + music bed over the whole length, master -1.5 dBTP).
usage: MUJOCO_GL=egl python scripts/render_before_after.py OUT.mp4 BEFORE.npz B0 B1 AFTER.npz A0 A1 --lb "Gripper friction 2.2 (old simulator setting)" --la "Gripper friction 0.3 (realistic)" --title "Move 9. O-O (White: AlphaZero)"
(the shorter side holds its last frame). Rendering uses <= 2 workers per tile (dibs: --vram 2G each)."""
import argparse, json, os, shutil, subprocess, tempfile

import cv2
import numpy as np
from scipy.io import wavfile

from ik_chess.audio import mix, sfx
from ik_chess.record import draw_caption, render_trace

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("before"); ap.add_argument("b0", type=int); ap.add_argument("b1", type=int)
ap.add_argument("after"); ap.add_argument("a0", type=int); ap.add_argument("a1", type=int)
ap.add_argument("--lb", required=True); ap.add_argument("--la", required=True); ap.add_argument("--title", default="")
ap.add_argument("--zoom", default="g1", help="square to magnify in the bottom bar of each half ('' = none); a green + marks its true centre")
ap.add_argument("--workers", type=int, default=2)
ap.add_argument("--mark", default=None, help="F0:F1:text, BEFORE-trace frames; shown as a third line on the left half while F0..F1 plays")
a = ap.parse_args()
FPS, INTERP = 25, 2
tmp = tempfile.mkdtemp(dir=os.path.expanduser("~/.cache/claude-scratch/video"))
try:
    ib, ia = np.arange(a.b0, a.b1), np.arange(a.a0, a.a1)
    vb, va = os.path.join(tmp, "b.mp4"), os.path.join(tmp, "a.mp4")
    for p, npz, idx in ((vb, a.before, ib), (va, a.after, ia)):
        render_trace(npz, p, workers=a.workers, indices=idx, fps=FPS, interp=INTERP, audio=False, caption="")
    vzb, vza = os.path.join(tmp, "zb.mp4"), os.path.join(tmp, "za.mp4")
    if a.zoom:                                                      # an overhead-camera 1080p render per half; the bottom-bar zoom is cut from it
        for p, npz, idx in ((vzb, a.before, ib), (vza, a.after, ia)):
            render_trace(npz, p, cam="overhead", inset=None, workers=a.workers, indices=idx, fps=FPS, interp=INTERP, audio=False, caption="")
    T = max(len(ib), len(ia)) * INTERP / FPS
    z = np.load(a.after)
    m = mix.sfx.render_sfx(json.loads(str(z["events"])), z["ctrl"], ia, INTERP, FPS, T)
    from ik_chess.audio import music
    n = int(T * sfx.SR)
    m = m[:n] + music.bed(T)[:n]
    m = m * np.float32(10 ** ((mix.MASTER_DBTP - mix.true_peak_dbtp(m)) / 20))
    wav = os.path.join(tmp, "a.wav")
    wavfile.write(wav, sfx.SR, m)
    lab = np.zeros((1080, 1920, 3), np.uint8)                       # white outlined text on black; blended with `lighten` so only the text shows
    for x0, lines in ((0, [a.title, a.lb]), (960, [a.title, a.la])):
        tile = np.zeros((270, 960, 3), np.uint8)
        draw_caption(tile, [l for l in lines if l], height_ref=1080)
        lab[0:270, x0:x0 + 960] = tile
    zoom = None
    ring = np.zeros((1080, 1920, 4), np.uint8)                      # RGBA overlay: green ring = where the piece base should sit (nominal square centre, base radius 10.3 mm)
    if a.zoom:
        import pickle, mujoco
        from ik_chess import scene
        meta = pickle.loads(z["meta"].tobytes())
        model, _ = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
        d = mujoco.MjData(model); mujoco.mj_forward(model, d)
        cid = model.camera("overhead").id
        pc = d.cam_xmat[cid].reshape(3, 3).T @ (meta["layout"].square_xyz(a.zoom) - d.cam_xpos[cid])
        f = 540 / np.tan(np.deg2rad(model.cam_fovy[cid]) / 2)
        u, v = 960 + f * pc[0] / -pc[2], 540 - f * pc[1] / -pc[2]
        Z = 3                                                       # zoom factor: crop 160x90 -> 480x270, the square centre lands at (240, 135)
        zoom = (int(round(u)) - 80, int(round(v)) - 45)
        rpx = int(round(Z * f * 0.0103 / -pc[2]))
        for x0 in (0, 960):
            cx, cy = x0 + 240, 810 + 135
            cv2.circle(ring, (cx, cy), rpx, (0, 255, 0, 255), 2, cv2.LINE_AA)
            cv2.circle(ring, (cx, cy), 2, (0, 255, 0, 255), -1, cv2.LINE_AA)
            tile = np.zeros((270, 460, 3), np.uint8)
            draw_caption(tile, [f"overhead-camera view of {a.zoom}", "green ring = nominal", "base position"], height_ref=1080)
            lab[810:1080, x0 + 500:x0 + 960] = tile
    cv2.imwrite(os.path.join(tmp, "ring.png"), cv2.cvtColor(ring, cv2.COLOR_RGBA2BGRA))
    cv2.imwrite(os.path.join(tmp, "lab.png"), lab)
    mk = np.zeros((1080, 1920, 3), np.uint8)
    t0 = t1 = 0.0
    if a.mark:
        f0, f1, txt = a.mark.split(":", 2)
        t0, t1 = (int(f0) - a.b0) * INTERP / FPS, (int(f1) - a.b0) * INTERP / FPS + 0.4
        tile = np.zeros((270, 960, 3), np.uint8)
        draw_caption(tile, ["", "", txt], height_ref=1080)
        mk[0:270, 0:960] = tile
    cv2.imwrite(os.path.join(tmp, "mark.png"), mk)
    T_ = f"{T:.2f}"
    hold = f"tpad=stop_mode=clone:stop_duration={T_},trim=duration={T_},setpts=PTS-STARTPTS"
    fc = ""
    for i, nm, zi in ((0, "l", 6), (1, "r", 7)):
        fc += f"[{i}:v]scale=960:540,{hold},pad=960:1080:0:270:black[t{i}];"
        if zoom:
            fc += f"[{zi}:v]crop=160:90:{zoom[0]}:{zoom[1]},scale=480:270:flags=lanczos,{hold}[zz{i}];[t{i}][zz{i}]overlay=0:810[{nm}];"
        else:
            fc += f"[t{i}]null[{nm}];"
    fc += ("[l][r]hstack[h];[h][5:v]overlay=0:0:format=auto,format=gbrp[c];[3:v]format=gbrp[lb];[4:v]format=gbrp[mk];[c][lb]blend=all_mode=lighten[c2];"
           f"[c2][mk]blend=all_mode=lighten:enable='between(t,{t0:.2f},{t1:.2f})',format=yuv420p[v]")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", vb, "-i", va, "-i", wav, "-loop", "1", "-framerate", str(FPS), "-i", os.path.join(tmp, "lab.png"),
                    "-loop", "1", "-framerate", str(FPS), "-i", os.path.join(tmp, "mark.png"),
                    "-loop", "1", "-framerate", str(FPS), "-i", os.path.join(tmp, "ring.png"), *(["-i", vzb, "-i", vza] if zoom else []),
                    "-filter_complex", fc, "-map", "[v]", "-map", "2:a", "-t", f"{T:.2f}", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p",
                    "-c:a", "aac", "-b:a", "192k", "-r", str(FPS), a.out], check=True)
    print("wrote", a.out, T, "s")
finally:
    shutil.rmtree(tmp, ignore_errors=True)
