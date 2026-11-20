"""Two robots play a full PGN game: White arm on the far side, Black arm near, one shared clock (each arm presses ITS button).
python scripts/play_game.py --pgn games/x.pgn --arm long --title "AlphaZero vs Stockfish 8, 2017" --out-prefix demos/az_sf
Writes <prefix>_log.json (per-move stats), <prefix>.trace.npz, and (with --render) <prefix>.mp4 (full speed), <prefix>_timelapse.mp4
(special moves slower) and <prefix>_final.gif."""
import argparse, json, subprocess, sys, time
from pathlib import Path
import chess, chess.pgn
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player, move_kind
from ik_chess.world import SimWorld


def load_pgn(path):
    g = chess.pgn.read_game(open(path))
    b = g.board()
    mv = list(g.mainline_moves())
    for m in mv:
        assert m in b.legal_moves, m
        b.push(m)
    return g, mv, b


def resolve_scan_robot(s, pl):
    """--scan-robot: None | white | black | arm index -> arm index (or None)."""
    m = {"white": pl.robot_for(True), "black": pl.robot_for(False)}
    return None if s is None else (m[s] if s in m else int(s))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--pgn", required=True)
    ap.add_argument("--title", default="")
    ap.add_argument("--arm", default="long")
    ap.add_argument("--square", type=float, default=None)
    ap.add_argument("--border", type=float, default=0.025)
    ap.add_argument("--mode", default="wrist")
    ap.add_argument("--adjust", action="store_true")
    ap.add_argument("--offset", type=float, default=0.10)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--max-plies", type=int, default=999)
    ap.add_argument("--retries", type=int, default=3)
    ap.add_argument("--out-prefix", required=True)
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--power-down", action="store_true", help="after the last ply park both arms at the power-down pose (w.park_q) and mark them unpowered: the only torque-off path (issue #113)")
    ap.add_argument("--render-only", action="store_true", help="render <prefix>.trace.npz and exit")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--names", default="White,Black")
    ap.add_argument("--piece-set", default="polyhaven_staunton", help="kripner (lathe) | polyhaven_staunton | khronos_abeautifulgame (real Staunton meshes, asymmetric knights)")
    ap.add_argument("--near-gap", type=float, default=None, help="pan axis to playing area (m); default = the arm rule")
    ap.add_argument("--random-knights", action="store_true", help="random knight yaw instead of facing the opponent")
    ap.add_argument("--time-base", type=float, default=1500.0, help="chess clock: seconds per side (FIDE Art. 6), default 25 min")
    ap.add_argument("--time-inc", type=float, default=10.0, help="chess clock: Fischer increment per move, seconds")
    ap.add_argument("--boardscan", action="store_true", help="periodic board check (overhead + diagonal locate_pieces) at the start of every turn and after every place: FLAGS pieces more than 3 mm off and logs would-re-centre (re-centring needs --boardscan-recentre)")
    ap.add_argument("--boardscan-recentre", action="store_true", help="opt in: let the board scan re-centre flagged pieces (default: flag only, log would-re-centre)")
    ap.add_argument("--scan-every", type=int, default=None, help="issue #112: scheduled board check instead of every turn: every N plies and after a capture or castling (implies --boardscan)")
    ap.add_argument("--scan-trigger-frac", type=float, default=0.10, help="re-centre only pieces whose perceived offset is at least this fraction of the square side (and k_sigma x its sigma); the wrist look at the hover must measure 70 %% of it")
    ap.add_argument("--scan-k-sigma", type=float, default=2.0)
    ap.add_argument("--displace", default="", help="TEST (issue #112): 'e2:5:30,d7:6:200' = square:mm:deg, nudge those pieces off-centre before ply --displace-at (a stand-in for setup jitter / a bumped piece)")
    ap.add_argument("--misalign", default="", help="TEST (issue #128): 'N[:seed[:min_mm:max_mm]]' misaligned start: N random pieces of BOTH colours (no knights unless --misalign-knights) displaced min..max mm (default 8..15: visible on video) with a random yaw, seeded, applied before ply --displace-at")
    ap.add_argument("--misalign-knights", action="store_true")
    ap.add_argument("--scan-robot", default=None, help="issue #128: white | black | arm index. Only this arm checks the board and adjusts, BOTH colours' pieces (FIDE 4.2: the player on the move may adjust any piece, announced); checks run on its own turns")
    ap.add_argument("--displace-at", type=int, default=2, help="0-based ply before which --displace is applied")
    ap.add_argument("--setup-only", action="store_true", help="TEST: build the world, player and scan from the arguments, then return the player (no game)")
    ap.add_argument("--resume", action="store_true", help="continue from <prefix>.state.pkl (saved after every ply)")
    a = ap.parse_args(argv)
    if a.render_only:
        render(a.out_prefix + ".trace.npz", a)
        return
    import os as _os2
    hold_oracle = _os2.environ.get("IK_HOLD_ORACLE", "0") == "1"
    ORACLE_NOTE = "\nInterim: held-piece pose read from the simulator (oracle)" if hold_oracle else ""
    print("RUN META: hold_oracle =", hold_oracle, "(held-piece pose in the gripper read from the simulator, interim shortcut)" if hold_oracle else "", flush=True)
    g, moves, final = load_pgn(a.pgn)
    names = a.names.split(",")
    sq = a.square or default_square(a.arm)
    L = layout_for(sq, a.arm, two_robots=True, border=a.border, piece_set=a.piece_set, **({'near_gap': a.near_gap} if a.near_gap else {}))
    w = SimWorld(L, seed=a.seed, arm=a.arm, offset_frac=a.offset, knight_tidy=not a.random_knights)
    w.reset_arms()
    import os as _os
    mos = [Skills(w, k, log=(print if _os.environ.get('IK_VERBOSE') else None)) for k in range(2)]
    for _m in mos:
        _m.log_ik = bool(_os.environ.get('IK_VERBOSE'))
    ref = None
    if a.mode == "wrist":
        from ik_chess.vision import Refiner
        ref = Refiner(w, 0.0, 0.0, seed=a.seed)
    pl = Player(w, mos, a.mode, refiner=ref)
    pl.adjust = a.adjust
    if a.boardscan or a.scan_every is not None:
        from ik_chess.boardscan import BoardScan
        pl.scan = BoardScan(w, seed=a.seed)
        pl.scan_recentre = a.boardscan_recentre
        pl.scan_robot = resolve_scan_robot(a.scan_robot, pl)
        if a.scan_every is not None:
            from ik_chess.boardscan import ScanPolicy
            pl.scan_policy = ScanPolicy(every_n_plies=a.scan_every, square_mm=L.square * 1000, trigger_frac=a.scan_trigger_frac, k_sigma=a.scan_k_sigma)
    board = chess.Board()
    pl.reset(board)
    if a.setup_only:
        return pl
    from ik_chess.clock import ChessClock, TimeControl
    ChessClock(w, TimeControl(a.time_base, a.time_inc))      # counts the side to move down in sim time; presses come from physics contact
    from ik_chess.record import Trace
    tr = Trace(w, every=4)
    tr.attach_skills(mos)
    for mo_ in mos:
        mo_.trace = tr
    log, t_start = [], time.time()
    start = 0
    import os, pickle
    state_f = a.out_prefix + ".state.pkl"
    if a.resume and os.path.exists(state_f):
        st = pickle.load(open(state_f, "rb"))
        pl.restore(st["ck"])
        a.title = a.title or st.get("title", "")          # a resumed run keeps the title of the first run (the overlay must not change mid-game)
        tr.q, tr.cap, tr.flag, tr.n = st["tr"][:4]
        if len(st["tr"]) > 4:
            tr.ctrl, tr.tau, tr.plans = st["tr"][4:7]
        if len(st["tr"]) > 7:
            tr.events, tr.plyarr, tr.aborted = st["tr"][7:10]
        if len(st["tr"]) > 10:
            tr.clk = st["tr"][10]
        log, start = st["log"], st["ply"]
        for mv in moves[:start]:
            board.push(mv)
        print("resumed after ply", start, flush=True)
    disp_log = []
    for i, mv in enumerate(moves[:a.max_plies]):
        if i < start:
            continue
        if (a.displace or a.misalign) and i == a.displace_at:
            items = [(x.split(":") + [None])[:4] for x in a.displace.split(",") if x]
            if a.misalign:
                mp = a.misalign.split(":") + ["0", "8", "15"][len(a.misalign.split(":")) - 1:]
                n_m, sd, lo_m, hi_m = int(mp[0]), int(mp[1]), float(mp[2]), float(mp[3])
                rg = np.random.default_rng(sd)
                cand = sorted(sq_ for sq_, n_ in pl.sq2name.items() if a.misalign_knights or w.typ[n_] != "N")
                for sq_ in rg.permutation(cand)[:n_m]:
                    items.append([str(sq_), f"{rg.uniform(lo_m, hi_m):.2f}", f"{rg.uniform(0, 360):.1f}", f"{rg.uniform(0, 360):.1f}"])
            for dsq, dmm, ddeg, dyaw in items:
                dn = pl.sq2name[dsq]
                qa = w.qadr[dn]
                yaw = np.radians(float(dyaw)) if dyaw is not None else 2 * np.arctan2(w.d.qpos[qa + 6], w.d.qpos[qa + 3])
                w.put(dn, w.L.square_xy(dsq) + float(dmm) / 1000 * np.array([np.cos(np.radians(float(ddeg))), np.sin(np.radians(float(ddeg)))]), yaw)
                disp_log.append(dict(sq=dsq, piece=str(dn), start_mm=float(dmm)))
                print(f"DISPLACED {dn} on {dsq} by {dmm} mm at {ddeg} deg (before ply {i})", flush=True)
            import mujoco as _mj
            _mj.mj_forward(w.m, w.d)
        san = board.san(mv)
        kind = move_kind(board, mv)
        tr.caption = f"{a.title}\nMove {i // 2 + 1}{'.' if i % 2 == 0 else '...'} {san}   ({'White' if board.turn else 'Black'}: {names[0 if board.turn else 1]})" + ORACLE_NOTE
        tr.special = kind != "normal" or "+" in san or "#" in san
        mark = tr.mark()
        tr.ply = i + 1
        n_fail = []
        r, nre = pl.play_with_retries(board, mv, a.retries)          # no state restore: retries continue from the real state
        print(i + 1, san, kind, "OK" if r.ok else f"FAIL {r.phase}: {r.why}", f"retries={nre} err={r.err_mm:.1f}mm t={r.sim_s:.1f}s knocked={r.knocked} tilt={r.max_tilt:.0f}",
              f"wall={time.time() - t_start:.0f}s", flush=True)
        log.append(dict(ply=i + 1, san=san, kind=kind, ok=r.ok, retries=nre, first_try_ok=(r.ok and nre == 0), phase=r.phase, why=r.why,
                        err_mm=r.err_mm, sim_s=r.sim_s, knocked=r.knocked, max_tilt=r.max_tilt, adjusts=r.adjusts, timeline=r.timeline, failed_attempts=list(pl.attempt_log), events=r.events, min_clear_mm=r.min_clear_mm, grasps=r.grasps, place=r.place, touches=r.touches, drag=r.drag, tray_tilted=r.tray_tilted, nontarget_max_disp_mm=r.nontarget_max_disp_mm, scan=list(pl.scan_log),  clear_violations=r.clear_violations, err_king_mm=r.err_king_mm, err_rook_mm=r.err_rook_mm, n74=pl.n74, n_7_4_events=pl.n74, paused=pl.paused, state_restores=0, eventual_ok_no_restore=bool(r.ok)))
        if not r.ok:
            break
        board.push(mv)
        json.dump(dict(args=dict(vars(a), hold_oracle=hold_oracle), plies=log, clock=w.chess_clock.summary(), displaced=[dict(x, final_mm=round(float(np.linalg.norm(w.pos(x['piece'])[:2] - w.L.square_xy(w.L.square_of_xy(w.pos(x['piece'])[:2]) or x['sq'])) * 1000), 2)) for x in disp_log]), open(a.out_prefix + "_log.json", "w"), indent=1, default=float)
        pickle.dump(dict(ck=pl.checkpoint(), tr=(tr.q, tr.cap, tr.flag, tr.n, tr.ctrl, tr.tau, tr.plans, tr.events, tr.plyarr, tr.aborted, tr.clk), log=log, ply=i + 1, title=a.title), open(state_f + ".tmp", "wb"))
        os.replace(state_f + ".tmp", state_f)
    tr.special = False
    if a.power_down:
        for _m in mos:
            try:
                _m.power_down()
            except Exception as e_:        # a failed ply can leave a piece in the jaws: report it, never lose the trace
                print(f"POWER-DOWN REFUSED robot {_m.k}: {e_}", flush=True)
    tr.hold(60)
    npz = a.out_prefix + ".trace.npz"
    tr.save(npz)
    try:                       # #109/#111: carry heights, per-trajectory times / jerk / binding limits (empty lists when the old code paths ran)
        json.dump(dict(runs=[sv.run_log for sv in w.servos], law=[sv.law_log for sv in w.servos], carry=[m.carry_log for m in mos], place=[m.place_log for m in mos], direct=[(m.direct_log, m.direct_times) for m in mos],
                       env={k: v for k, v in os.environ.items() if k.startswith("IK_")}), open(a.out_prefix + "_runs.json", "w"), default=float)
    except Exception as e_:
        print("runs dump failed:", e_, flush=True)
    ok = sum(x["ok"] for x in log)
    print("plies ok", ok, "of", len(moves[:a.max_plies]), "first-try ok", sum(x["first_try_ok"] for x in log),
          "total sim time %.0f s" % sum(x["sim_s"] for x in log), flush=True)
    if a.render:
        render(npz, a)


def render(npz, a):
    """1920x1080, 8x MSAA, 8192 shadow map, CRF 18. Full speed: trace frames (12.5 Hz) x2 linear interpolation = 25 fps real time.
    Time-lapse: 10x normal moves, 3x captures/castling/checks. GIF: the last seconds (the final position), small. Run with
    MUJOCO_GL=egl on the GPU through dibs; osmesa works but is slow and has no MSAA."""
    from ik_chess.record import lapse_indices, render_trace
    z = np.load(npz)
    flags = z["flag"]
    out = a.out_prefix
    render_trace(npz, out + ".mp4", size=(1920, 1080), workers=a.workers, crf=18, fps=25, interp=2)
    render_trace(npz, out + "_timelapse.mp4", size=(1920, 1080), workers=a.workers, crf=18, indices=lapse_indices(flags, 5.0, 1.5), fps=25)
    n = len(z["q"])
    tail = list(range(max(0, n - 100), n))
    render_trace(npz, out + "_final_tmp.mp4", size=(960, 540), workers=a.workers, crf=20, indices=tail, fps=12.5, inset=None, interp=1)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", out + "_final_tmp.mp4", "-vf", "fps=10,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse",
                    out + "_final.gif"], check=True)
    Path(out + "_final_tmp.mp4").unlink()


if __name__ == "__main__":
    main()
