"""Does our corner detector (BoardNet + lattice fit) still find the PLAYING-AREA corners when the border is wide? Renders a stylised board
(squares + border + pieces, flat colours) from the camera chosen by overhead_pose and runs BoardNet on CPU.
Env: BOARD_CELL, BOARD_NEAR, BOARD_BORDER, KING_MM (geom.py). python border_detector_check.py OUT.json OUT.png"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).parent))
sys.path[:0] = ["/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/src/pieces"]
import geom
from overhead_pose import default_board_model, overhead_pose
import render_overhead as RO

PIECES = "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces"
sys.path.insert(0, PIECES + "/src/pieces")
from infer import board_probs  # noqa: E402,F401
from infer import fit_board, letterbox, to_input  # noqa: E402
from models import BoardNet  # noqa: E402

bm = default_board_model(geom.CELL, geom.BORDER_MM, arm="extended")
pose = overhead_pose(bm, arm=None)
RO.render(pose, geom.KING_MM, sys.argv[2])
img = cv2.resize(cv2.imread(sys.argv[2]), (1280, 720), interpolation=cv2.INTER_CUBIC)
net = BoardNet().eval()
net.load_state_dict(torch.load(PIECES + "/results/pieces/multiset/board_r2/board.pt", map_location="cpu"))
im512, A = letterbox(img)
with torch.no_grad():
    prob = torch.sigmoid(net(to_input(im512)[None]).float())[0].numpy()
res = fit_board(prob, A)
cam = geom.Cam(pose["eye_mm"], pose["look_at_mm"])
true_pa = np.array([cam.proj(geom.uv_to_world(np.array([u], float), np.array([v], float)))[0][0] for u, v in ((0, 0), (8, 0), (8, 8), (0, 8))])
b = geom.BORDER_MM / geom.CELL
true_outer = np.array([cam.proj(geom.uv_to_world(np.array([u], float), np.array([v], float)))[0][0] for u, v in ((-b, -b), (8 + b, -b), (8 + b, 8 + b), (-b, 8 + b))])
out = dict(square=geom.CELL, border=geom.BORDER_MM, ok=bool(res["ok"]))
if res["ok"]:
    c = np.array(res["corners"])
    def err(T):   # per-corner distance to the nearest true corner, in squares of the local scale (px per square at the board centre)
        return [float(np.min(np.linalg.norm(T - p, axis=1))) for p in c]
    pxsq = pose["metrics"]["px_mean"]
    out.update(n_matched=res["n_matched"], err_playing_area_sq=[round(e / pxsq, 2) for e in err(true_pa)], err_outer_border_sq=[round(e / pxsq, 2) for e in err(true_outer)])
json.dump(out, open(sys.argv[1], "w"))
print(out)
