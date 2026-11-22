"""Per-tick clearance probe of ONE planned move on the housed stock-rig twin (any tree).
usage: probe_clearance.py TREE GAME SAN OUT_PREFIX      (GAME: replan_games.GAMES key; SAN: the robot's move in it)
EVERY tick of the plan's stream (plan.traj = the q_cmd stream the servos get, 50 Hz) is checked, none skipped. For each tick:
  nontarget: smallest distance (mm) from any ARM geom to any piece that is NOT part of the move (excluded: the moved piece, the
             captured piece, the castling rook / en passant victim); reported with the piece, the arm geom's name and body, the phase;
  target:    smallest distance of the moved piece to arm geoms that are not jaw pads (pad contact is the intended grasp);
  per arm part: the minimum over the stream, for non-target pieces.
Writes OUT_PREFIX.json and OUT_PREFIX.png (min non-target distance vs tick, coloured by phase)."""
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
tree, game, san_t, out = Path(sys.argv[1]).resolve(), sys.argv[2], sys.argv[3], sys.argv[4]
sys.path.insert(0, str(tree / "ik_chess")); sys.path.insert(0, str(tree / "src"))
import chess  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.session import DRY, Session  # noqa: E402

GAMES = {"game1": "Nf3 g6 d4 Bg7 c4 Nf6 Nc3 O-O", "ruy": "e4 e5 Nf3 Nc6 Bb5 a6 Ba4 Nf6 O-O Be7 Re1 b5 Bb3 d6 c3 O-O",
         "scandinavian": "e4 d5 exd5 Qxd5 Nc3 Qa5 d4 c6 Nf3 Nf6", "qga": "d4 d5 c4 dxc4 Nf3 Nf6 e3 e6 Bxc4 c5"}
cfg = Config.load(str(tree / "calib" / "ik_real.json"))
cfg.setup = dict(cfg.setup); cfg.setup["piece_profiles"] = str(tree / "calib" / "piece_profiles.json")
if cfg.hand_eye and not Path(cfg.hand_eye).exists():
    cfg.hand_eye = str(tree / "calib" / "wrist_hand_eye.json")
s = Session(cfg, load_model(str(tree / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
tw = s.twin; w = tw.w; m = w.m; rb = w.meta["robots"][0]
board = chess.Board(); mv = None
for i, t in enumerate(GAMES[game].split()):
    mv0 = board.parse_san(t)
    if i % 2 == 1 and t == san_t:
        mv = mv0; break
    board.push(mv0)
b0 = board.copy()
plan = s.robot_move(b0, mv).plan
assert plan.ok, plan.why
tr = np.asarray(plan.traj)
tw._begin(tw.ready_q(), b0)                         # pieces back where they stand before the move
try:
    from real.phases import plan_phases
    phases = list(plan_phases(plan, lambda q5: float(tw.tcp_of(q5)[2])))
except Exception:
    phases = ["?"] * len(tr)

shoulder = int(rb["shoulder"])
def under(b, root):
    while b > 0:
        if b == root: return True
        b = int(m.body_parentid[b])
    return False
base = int(m.body_parentid[shoulder])
arm = [g for g in range(m.ngeom) if (under(int(m.geom_bodyid[g]), shoulder) or int(m.geom_bodyid[g]) == base) and m.geom(g).name != "floor"]
def gname(g):
    return (m.geom(g).name or f"geom{g}") + "@" + (m.body(m.geom_bodyid[g]).name or "")
is_pad = lambda g: any(k in gname(g).lower() for k in ("jaw", "pad", "finger"))
tgt_sq = {mv.from_square, mv.to_square}
if b0.is_castling(mv):
    r = chess.square_rank(mv.to_square); kingside = chess.square_file(mv.to_square) == 6
    tgt_sq |= {chess.square(7 if kingside else 0, r), chess.square(5 if kingside else 3, r)}
if b0.is_en_passant(mv):
    tgt_sq.add(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
tgt, non = {}, {}
for sq in chess.SQUARES:
    if b0.piece_at(sq) is None: continue
    n = w.piece_for_square(chess.square_name(sq))
    if n is None: continue
    gs = [int(g) for g in np.flatnonzero(m.geom_bodyid == w.bid[n])]
    (tgt if sq in tgt_sq else non)[f"{b0.piece_at(sq).symbol()}{chess.square_name(sq)}"] = gs
src = mv.from_square
moved = f"{b0.piece_at(src).symbol()}{chess.square_name(src)}"
d = mujoco.MjData(m); d.qpos[:] = w.d.qpos
CAP = 0.05
rows = []; part_min = {}
for k, q in enumerate(tr):
    for a, v in zip(rb["qadr"], q[:6]): d.qpos[a] = v
    mujoco.mj_kinematics(m, d)
    best = (CAP * 1000, None, None); tbest = (CAP * 1000, None)
    for pn, gs in non.items():
        for pg in gs:
            for g in arm:
                x = 1000 * mujoco.mj_geomDistance(m, d, g, pg, CAP, None)
                if x < best[0]: best = (x, pn, gname(g))
                key = gname(g); 
                if x < part_min.get(key, (CAP * 1000,))[0]: part_min[key] = (round(x, 2), pn, k, phases[k])
    for pg in tgt.get(moved, []):
        for g in arm:
            if is_pad(g): continue
            x = 1000 * mujoco.mj_geomDistance(m, d, g, pg, CAP, None)
            if x < tbest[0]: tbest = (x, gname(g))
    rows.append(dict(tick=k, phase=phases[k], nontarget_mm=round(best[0], 2), piece=best[1], part=best[2], target_nonpad_mm=round(tbest[0], 2), target_part=tbest[1]))
worst = min(rows, key=lambda r: r["nontarget_mm"]); tw_ = min(rows, key=lambda r: r["target_nonpad_mm"])
by_phase = {}
for r in rows:
    by_phase[r["phase"]] = min(by_phase.get(r["phase"], 1e9), r["nontarget_mm"])
res = dict(tree=str(tree), game=game, san=san_t, ticks=len(tr), targets=sorted(tgt), moved=moved, worst_nontarget=worst, worst_target_nonpad=tw_,
           min_nontarget_by_phase={k: round(v, 2) for k, v in by_phase.items()},
           parts=dict(sorted(part_min.items(), key=lambda kv: kv[1][0])[:8]),
           ticks_below_0p6=sum(r["nontarget_mm"] < 0.6 for r in rows), ticks_below_0=sum(r["nontarget_mm"] < 0 for r in rows), rows=rows)
json.dump(res, open(out + ".json", "w"))
print({k: v for k, v in res.items() if k != "rows"}, flush=True)
try:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    ph = sorted(set(phases)); cols = {p: plt.cm.tab10(i % 10) for i, p in enumerate(ph)}
    fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
    for p in ph:
        ii = [i for i, r in enumerate(rows) if r["phase"] == p]
        ax[0].scatter(ii, [rows[i]["nontarget_mm"] for i in ii], s=4, color=cols[p], label=p)
        ax[1].scatter(ii, [rows[i]["target_nonpad_mm"] for i in ii], s=4, color=cols[p])
    ax[0].axhline(0.6, color="r", ls="--", lw=.8); ax[0].axhline(0, color="k", lw=.6)
    ax[0].set_ylim(-3, 25); ax[1].set_ylim(-3, 25)
    ax[0].set_ylabel("non-target piece to arm (mm)"); ax[1].set_ylabel(f"moved piece {moved} to non-pad arm (mm)"); ax[1].set_xlabel("tick (20 ms)")
    ax[0].legend(ncol=5, fontsize=7); ax[0].set_title(f"{game} {san_t}: every tick of the stream; closest {worst['nontarget_mm']} mm {worst['piece']} / {worst['part']} / {worst['phase']}")
    fig.savefig(out + ".png", dpi=110)
except Exception as e:
    print("no plot", e)
