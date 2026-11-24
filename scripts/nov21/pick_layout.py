"""Pick 6 squares (one per piece type) whose projected piece volumes (cylinder r 14 mm, h 75 mm) overlap nothing else
in either fixed camera, preferring central squares away from the cable side. Writes measure_layout.json."""
import json, sys, itertools
from pathlib import Path
import cv2, numpy as np

IK = Path.home() / "Desktop/chess/chess-bot-ik-real"
sys.path.insert(0, str(IK / "ik_chess")); sys.path.insert(0, str(IK / "src/robot"))
from real.config import Config  # noqa: E402
from real.boardlayout import layout_from_board_model  # noqa: E402
from board_geometry import Camera, load_board_model  # noqa: E402

cfg = Config.load(IK / "calib/ik_real.json")
L = layout_from_board_model(load_board_model(IK / "calib/board_model.json"), cfg.robot_color, cfg.setup, cfg.arm)
cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(IK / "calib/extrinsics_overhead.json"))}
top = L.board_top * 1000
cands = [f + r for r in "3456" for f in "abcdefgh"] + [f + r for r in "27" for f in "bcdefg"]
ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)


SIZE = {"king": 72, "queen": 62, "bishop": 56, "knight": 52, "rook": 46, "pawn": 42}     # rough height + margin, mm
cands = [f + r for r in "23456" for f in "abcdefgh"]


def poly(sq, v, h):
    c = L.square_xy(sq) * 1000
    pts = [[c[0] + 13 * np.cos(a), c[1] + 13 * np.sin(a), top + z] for a in ang for z in (0, h)]
    return cv2.convexHull(np.round(cams[v].project(np.array(pts))).astype(np.int32))


def overlap(a, ha, b, hb):
    for v in cams:
        m1 = np.zeros((720, 1280), np.uint8); m2 = m1.copy()
        cv2.fillPoly(m1, [poly(a, v, ha)], 1); cv2.fillPoly(m2, [poly(b, v, hb)], 1)
        if (m1 & m2).any():
            return True
    return False


cen = np.array(L.center) * 1000
order = sorted(cands, key=lambda s: np.linalg.norm(L.square_xy(s) * 1000 - cen))
lay = {}
for t in SIZE:
    for sq in order:
        if sq in lay:
            continue
        if all(not overlap(sq, SIZE[t], o, SIZE[ot]) for o, ot in lay.items()):
            lay[sq] = t
            break
    else:
        print("no free square for", t)
print(lay)
json.dump(lay, open(Path(sys.argv[1]) / "measure_layout.json", "w"))
