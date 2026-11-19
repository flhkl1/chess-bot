"""1080p EGL renders of the piece sets: (a) lineup of K Q R B N P (+2nd king) of every set under one fixed camera, (b) the three sim cameras
(overhead, diag, wrist) of each set's start position.   python render_piece_sets.py OUTDIR [set ...]     (MUJOCO_GL=egl)"""
import os, sys
os.environ.setdefault("MUJOCO_GL", "egl")
from pathlib import Path
import numpy as np, chess, mujoco, cv2
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import piece_sets as ps
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
names = sys.argv[2:] or ["polyhaven_staunton@57"] + list(ps.SPECS)
W, H = 1920, 1080


def layout(n):
    if "@" in n:
        b, s = n.split("@")
        return layout_for(float(s) * 1e-3, "long", border=0.025, two_robots=True, near_gap=0.100, piece_set=b).with_(piece_scale=float(s) * 1e-3 / 0.0309)   # uncapped: the old x(square/30.9 mm) scale (layout_for now caps the king at 95 mm)
    return ps.layout_for_set(n)


def caption(img, text, sub=""):
    cv2.rectangle(img, (0, 0), (img.shape[1], 70), (20, 20, 20), -1)
    cv2.putText(img, text, (20, 42), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 255), 2, cv2.LINE_AA)
    if sub:
        cv2.putText(img, sub, (20, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1, cv2.LINE_AA)
    return img


for n in names:
    L = layout(n)
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.0, cam_w=W, cam_h=H)
    w.setup(chess.Board()); w.reset_arms()
    m, d = w.m, w.d
    r = mujoco.Renderer(m, H, W)
    heights = {t: ps_h for t, ps_h in ((t, w.L.piece_scale * __import__("ik_chess.geometry", fromlist=["PIECE_SETS"]).PIECE_SETS[L.piece_set][{"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}[t]]["h"]) for t in "KQRBNP")}
    sub = f"king {heights['K']*1e3:.0f} mm  queen {heights['Q']*1e3:.0f}  rook {heights['R']*1e3:.0f}  bishop {heights['B']*1e3:.0f}  knight {heights['N']*1e3:.0f}  pawn {heights['P']*1e3:.0f}   square {L.square*1e3:.1f} mm"
    for cam in ("overhead", "diag", "r0_wrist"):
        r.update_scene(d, camera=cam)
        cv2.imwrite(str(out / f"{n.replace('@','_')}_{cam}.png"), caption(cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR), f"{n}: {cam}", sub))
    # lineup: white K Q R B N P in a row on the board top, fixed camera (same real scale in every image)
    order = ["w_K_0", "w_Q_0", "w_R_0", "w_B_0", "w_N_0", "w_P_0", "b_K_0"]
    for k, nm in enumerate(w.names):
        if nm not in order:
            d.qpos[w.qadr[nm]:w.qadr[nm] + 3] = [3 + 0.05 * k, 3, 0.0]
    for k, nm in enumerate(order):
        d.qpos[w.qadr[nm]:w.qadr[nm] + 7] = [0.0 + (k - 3) * 0.055, L.center[1], L.board_top + 0.0005, 1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    for g in range(m.ngeom):            # hide both arms in the lineup (visual only)
        if m.body(m.geom_bodyid[g]).name.startswith(("r0_", "r1_")):
            m.geom_rgba[g, 3] = 0
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat = [0.0, L.center[1], L.board_top + 0.045]; cam.distance = 0.55; cam.azimuth = 90; cam.elevation = -6
    r.update_scene(d, camera=cam)
    cv2.imwrite(str(out / f"{n.replace('@','_')}_lineup.png"), caption(cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR), f"{n}: K Q R B N P + black K", sub))
    r.close(); print(n, "done", flush=True)
