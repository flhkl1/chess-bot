"""Contact sheet of scorecard cells at their real sizes (issue #167): start position, threeq and overhead cameras, one PNG per cell + one sheet per arm (cells side by side).
    python scorecard_sheet.py OUT_DIR  ARM:BOARD:SET[:PLACEMENT|gap_mm[:none|official|team]] ...      e.g. long:b57:wood_war_admiral_44  stock:team27:measured:recommended
Run from the repo root with PYTHONPATH= MUJOCO_GL=osmesa through dibs."""
import os
import sys
from pathlib import Path

import chess
import cv2
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scorecard as SC  # noqa: E402
import matrix_check as MC  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def render_cell(arm, board, sset, near, wrist=None, size=(960, 540)):
    wrist = wrist or SC.default_wrist(arm)
    if wrist == "official":
        os.environ["IK_WRIST_HW"] = "1"
    else:
        os.environ.pop("IK_WRIST_HW", None)
    pset = MC.resolve_set(sset)
    riser = SC.RISER_MM.get((arm, board), 5.5) * 1e-3
    L = SC.make_layout(arm, board, pset, near if near else SC.NEAR_GAP[(arm, board)], riser, wrist)
    w = SimWorld(L, seed=1, arm=MC.ARMS[arm], offset_frac=0.0, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    mujoco.mj_forward(w.m, w.d)
    imgs = []
    for cam in ("threeq", "overhead"):
        r = mujoco.Renderer(w.m, size[1], size[0])
        r.update_scene(w.d, camera=cam)
        im = r.render().copy()
        r.close()
        k = L.piece_height("king") * 1000
        cv2.putText(im, f"{arm} {board} {sset}  square {L.square * 1000:.2f} mm  king {k:.0f} mm  riser {riser * 1000:.1f} mm  wrist {wrist}  near gap {L.center[1] * 1000:.0f}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        imgs.append(im)
    return np.concatenate(imgs, axis=1)


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for spec in sys.argv[2:]:
        p = spec.split(":")
        arm, board, sset = p[:3]
        near, wr = None, None
        if len(p) > 4:
            wr = p[4]
        if len(p) > 3 and p[3]:
            near = SC.PLACEMENTS[p[3]] if p[3] in SC.PLACEMENTS else float(p[3]) / 1000
        im = render_cell(arm, board, sset, near, wr)
        name = "_".join(p).replace(":", "_")
        cv2.imwrite(str(out / f"{name}.png"), cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
        rows.append(im)
        print("wrote", name, flush=True)


if __name__ == "__main__":
    main()
