"""Planning feasibility of recorded games on Jack's long-arm twin (his calib/ik_real_long.json and board model, 27 mm board). A MEASUREMENT, not a gate: it skips unless PF_GAMES is set
(game indices into ik_chess/games/world_championships.jsonl, comma separated) and writes one JSON line per game to $OUT_DIR/feas_<mode>_<shard>.jsonl:
  self   the robot plays BOTH sides: every fast plan (fastmove.plan) is made as `run.py replay --fast` makes them; per ply ok / motion seconds / the planner's reason
  black  `run.py match --robot-color black --script-game N`, dry: the robot plans its Black moves (plan + motion against the 10 s cap)
Shards: SHARD / NSHARDS (ci-run.yml sets them) take every NSHARDS-th game of PF_GAMES. Run through ci-run.yml only (osmesa, no hardware)."""
import json
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

GAMES = os.environ.get("PF_GAMES", "").strip()
ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not GAMES, reason="measurement only: set PF_GAMES")


def mine():
    ids = [g.strip() for g in GAMES.split(",") if g.strip()]
    k, n = int(os.environ.get("SHARD", "0")), int(os.environ.get("NSHARDS", "1"))
    return ids[k::n]


BOARD_MM = os.environ.get("PF_BOARD_MM", "").strip()          # e.g. 42: the same twin on a nominal board of that square size (PF_NEAR_MM: near playing edge from the pan axis, default 210)


def out_file(mode):
    d = Path(os.environ.get("OUT_DIR", "out"))
    d.mkdir(parents=True, exist_ok=True)
    return d / f"feas_{mode}{BOARD_MM}_{os.environ.get('SHARD', '0')}.jsonl"


def scaled_board(path, mm, near_mm):
    """Jack's measured board model with the playing area scaled about its centre to `mm` squares (same orientation and tilt) and moved along the board's own axis so the middle of the near (rank 8) edge is `near_mm`
    from the pan axis (the base origin of the robot frame)."""
    import numpy as np
    d = json.load(open(path))
    if os.environ.get("PF_NOMINAL") == "1":              # centred on the pan axis' forward line, yaw 0: robot = Black, files run along -x, ranks along -y (as default_board_model); height and method from Jack's model
        z = d["top_surface_z_mm"]
        c = np.array([0.0, near_mm + 4 * mm, z])
        f, r = np.array([-1.0, 0, 0]), np.array([0, -1.0, 0])
        a1 = c - 4 * mm * f - 4 * mm * r
        d.update(corners_mm={n: v.tolist() for n, v in {"a1": a1, "h1": a1 + 8 * mm * f, "h8": a1 + 8 * mm * (f + r), "a8": a1 + 8 * mm * r}.items()}, center_mm=c.tolist(), origin_mm=a1.tolist(),
                 files_dir=f.tolist(), ranks_dir=r.tolist(), normal=[0, 0, 1], yaw_deg=180.0, square_mm=float(mm), playing_area_mm=8.0 * mm)
        out = Path(os.environ.get("OUT_DIR", "out")) / f"board_model_{mm:g}.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(d))
        return str(out)
    k = mm / d["square_mm"]
    c = np.array(d["center_mm"], float)
    cor = {n: c + (np.array(v, float) - c) * k for n, v in d["corners_mm"].items()}
    mid = (cor["a8"] + cor["h8"]) / 2
    want = mid.copy()
    want[:2] = mid[:2] / np.linalg.norm(mid[:2]) * near_mm
    delta = want - mid
    d["corners_mm"] = {n: (v + delta).tolist() for n, v in cor.items()}
    d["center_mm"] = (c + delta).tolist()
    if d.get("origin_mm"):
        d["origin_mm"] = (c + (np.array(d["origin_mm"], float) - c) * k + delta).tolist()
    d["square_mm"] = float(mm)
    d["playing_area_mm"] = 8.0 * mm
    out = Path(os.environ.get("OUT_DIR", "out")) / f"board_model_{mm:g}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(d))
    return str(out)


def session(robot_color=None):
    os.chdir(ROOT)
    from real import cli
    bm = scaled_board(ROOT / "calib" / "board_model_long.json", float(BOARD_MM), float(os.environ.get("PF_NEAR_MM", "210"))) if BOARD_MM else None
    args = SimpleNamespace(config="calib/ik_real_long.json", board_model=bm, robot_color=robot_color, port=None, record=None, slow=False, execute=False, hover=False,
                           allow_nominal_board=False, no_cameras=True, cameras_only=False, no_recogniser=True)
    return cli.build(args)


def game(i):
    games = Path(ROOT / "ik_chess" / "games" / "world_championships.jsonl").read_text().splitlines()
    return json.loads(games[int(i)])


def test_self_play_plans():
    import chess
    import numpy as np
    from real import fastmove as FM
    s = session()
    FM.PLAN_BUDGET_S = 12.0
    f = out_file("self").open("a")
    for gi in mine():
        g = game(gi)
        t0 = time.time()
        board, taken, plies = chess.Board(), [], []
        lh = s.twin.plan_leave_home(np.asarray(s.home, float), board)
        q_ready = np.asarray(lh.traj[-1] if lh.ok and len(lh.traj) else s.twin.ready_q(), float)
        q = q_ready.copy()
        for ply, u in enumerate(g["uci"]):
            mv = chess.Move.from_uci(u)
            san = board.san(mv)
            s.twin.w.capture_order = list(taken)
            try:
                p = FM.plan(s.twin, board, mv, q, s.cfg, cap_plan_time=False)
                q = p.traj[-1]
                plies.append(dict(ply=ply, san=san, ok=True, motion_s=round(float(p.duration_s), 2)))
            except FM.FastPlanError as fe:
                q = q_ready.copy()
                plies.append(dict(ply=ply, san=san, ok=False, why=str(fe)[:400], over_cap="over the" in str(fe)))
            except Exception as ex:                                  # noqa: BLE001  (record, go on)
                q = q_ready.copy()
                plies.append(dict(ply=ply, san=san, ok=False, why=f"{type(ex).__name__}: {ex}"[:400], crashed=True))
            if board.is_capture(mv):
                pc = board.piece_at(mv.to_square) if not board.is_en_passant(mv) else board.piece_at(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
                taken.append((pc.color == chess.WHITE, pc.symbol().upper()))
            board.push(mv)
        bad = [x["ply"] for x in plies if not x["ok"]]
        f.write(json.dumps(dict(game=gi, id=g["id"], white=g["white"], black=g["black"], n=len(plies), first_bad=(bad[0] if bad else None), bad=bad, seconds=round(time.time() - t0), plies=plies)) + "\n")
        f.flush()
    f.close()


def test_robot_as_black_dry_match():
    from real.match.run import run_match
    s = session("black")
    f = out_file("black").open("a")
    for gi in mine():
        g = game(gi)
        ev, lines = [], []
        s.event = lambda name, **kw: ev.append(dict(kw, event=name))
        args = SimpleNamespace(fen=None, script_game=gi, max_plies=400, elo=1500, think=0.5, engine=None)
        t0 = time.time()
        err = None
        try:
            run_match(s, args, out=lines.append)
        except Exception as ex:                                      # noqa: BLE001
            err = f"{type(ex).__name__}: {ex}"[:400]
        moves = [dict(uci=e.get("uci"), done=e.get("done"), over_cap=e.get("over_cap"), plan_s=e.get("plan_s"), motion_s=e.get("motion_s")) for e in ev if e["event"] == "robot_move"]
        f.write(json.dumps(dict(game=gi, id=g["id"], n=len(g["uci"]), robot_moves=len(moves), moves=moves, error=err, tail=[str(x)[:300] for x in lines[-8:]], seconds=round(time.time() - t0))) + "\n")
        f.flush()
    f.close()
