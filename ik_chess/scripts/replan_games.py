"""Re-plan the team's real games (robot = Black) on the housed stock-rig twin and measure each move the same way on ANY tree.

usage: replan_games.py TREE GAME OUT.json     TREE = a checkout (ours, or the nov21-old tree); GAME in game1 ruy scandinavian qga
The measurement is independent of the planner under test: after each plan, the world is put back to the position before the move
and the plan's ticks are replayed through MuJoCo kinematics: distances (mm) of the wrist-camera housing to the arm's own links,
to the pieces (the pieces being moved excluded) and to the board; of the whole arm to the same pieces; wrist roll (deg); plan success,
duration. The config is the TREE's own calib/ik_real.json with its measured board model and hand-eye (the team's rig)."""
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
tree, game, out = Path(sys.argv[1]).resolve(), sys.argv[2], sys.argv[3]
sys.path.insert(0, str(tree / "ik_chess")); sys.path.insert(0, str(tree / "src"))
import chess  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.session import DRY, Session  # noqa: E402

GAMES = {   # (human, robot) SAN pairs; the robot is Black
    "game1": "Nf3 g6 d4 Bg7 c4 Nf6 Nc3 O-O",
    "ruy": "e4 e5 Nf3 Nc6 Bb5 a6 Ba4 Nf6 O-O Be7 Re1 b5 Bb3 d6 c3 O-O",
    "scandinavian": "e4 d5 exd5 Qxd5 Nc3 Qa5 d4 c6 Nf3 Nf6",
    "qga": "d4 d5 c4 dxc4 Nf3 Nf6 e3 e6 Bxc4 c5",
}
cfg = Config.load(str(tree / "calib" / "ik_real.json"))
cfg.setup = dict(cfg.setup)
cfg.setup["piece_profiles"] = str(tree / "calib" / "piece_profiles.json")
if cfg.hand_eye and not Path(cfg.hand_eye).exists():
    cfg.hand_eye = str(tree / "calib" / "wrist_hand_eye.json")
s = Session(cfg, load_model(str(tree / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
tw = s.twin
w = tw.w
m = w.m
rb = w.meta["robots"][0]
mount = [g for g in range(m.ngeom) if "wristmount_" in m.geom(g).name]
roll_b = int(m.body_parentid[rb["gbody"]])
parent_b = int(m.body_parentid[roll_b])
def under(b, root):
    while b > 0:
        if b == root:
            return True
        b = int(m.body_parentid[b])
    return False
shoulder = int(rb["shoulder"])
arm_geoms = [g for g in range(m.ngeom) if (under(int(m.geom_bodyid[g]), shoulder) or int(m.geom_bodyid[g]) == int(m.body_parentid[shoulder])) and m.geom(g).name != "floor"]
prox_bodies = set(); b = int(m.body_parentid[parent_b])
while b > 0:
    prox_bodies.add(b); b = int(m.body_parentid[b])
prox = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in prox_bodies and int(m.geom_bodyid[g]) != parent_b]
slab = [g for g in range(m.ngeom) if m.geom(g).name == "board_slab"]
d2 = mujoco.MjData(m)

def dmin(A, B, pd, cap=0.05):
    best = cap
    for a in A:
        for b in B:
            best = min(best, mujoco.mj_geomDistance(m, pd, a, b, cap, None))
    return 1000 * best

toks = GAMES[game].split()
board = chess.Board()
rows = []
for i, san in enumerate(toks):
    mv = board.parse_san(san)
    if i % 2 == 0:
        board.push(mv); continue
    b0 = board.copy()
    rep = s.robot_move(b0, mv)
    p = rep.plan
    r = dict(game=game, san=san, ok=bool(p.ok), why=p.why, ticks=len(p.traj), dur_s=round(p.duration_s, 1))
    if p.ok and len(p.traj):
        tw._begin(tw.ready_q(), b0)
        skip = {mv.from_square, mv.to_square}
        if b0.is_castling(mv):
            skip |= {chess.square(7 if chess.square_file(mv.to_square) == 6 else 0, chess.square_rank(mv.to_square)),
                     chess.square(5 if chess.square_file(mv.to_square) == 6 else 3, chess.square_rank(mv.to_square))}
        if b0.is_en_passant(mv):
            skip.add(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
        pieces = []
        for sq in chess.SQUARES:
            if b0.piece_at(sq) is not None and sq not in skip:
                n = w.piece_for_square(chess.square_name(sq))
                if n is not None:
                    pieces += [int(g) for g in np.flatnonzero(m.geom_bodyid == w.bid[n])]
        d2.qpos[:] = w.d.qpos
        tr = np.asarray(p.traj)
        ha, hp, hb, ap = [], [], [], []
        for q in tr[::3]:
            for a, v in zip(rb["qadr"], q[:6]):
                d2.qpos[a] = v
            mujoco.mj_kinematics(m, d2)
            if mount:
                ha.append(dmin(mount, prox, d2)); hp.append(dmin(mount, pieces, d2)); hb.append(dmin(mount, slab, d2))
            ap.append(dmin(arm_geoms, pieces, d2))
        r.update(roll_min_deg=round(float(np.degrees(tr[:, 4].min())), 1), roll_max_deg=round(float(np.degrees(tr[:, 4].max())), 1),
                 housing_arm_mm=round(min(ha), 1) if ha else None, housing_piece_mm=round(min(hp), 1) if hp else None,
                 housing_board_mm=round(min(hb), 1) if hb else None, arm_piece_mm=round(min(ap), 1))
    rows.append(r); print(r, flush=True)
    board.push(mv)
json.dump(dict(tree=str(tree), game=game, housing_geoms=len(mount), rows=rows), open(out, "w"), indent=1)
