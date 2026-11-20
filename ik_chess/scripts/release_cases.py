"""Release-slide cases under game-like conditions: play PRELUDE plies (game neighbours, carries, adjusts), then the move under test; report, for every piece released in
the test move, its xy shift after the release (drag metric, as in the arbiter) and WHEN it moved (settle / jaw opening / retreat), plus the final error.
python release_cases.py [CASE ...] [--seed N] [--offset F]     CASE = name from CASES (default all)"""
import sys, time
from pathlib import Path
import chess, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld

# name -> (start FEN or None, prelude UCI moves, move under test)
CASES = {
    "rook_a3":    (None, ["a2a4", "a7a5"], "a1a3"),
    "rook_h3":    (None, ["h2h4", "h7h5"], "h1h3"),
    "rook_mid":   (None, ["a2a4", "a7a5", "a1a3", "a8a6"], "a3d3"),
    "queen_h5":   (None, ["e2e4", "e7e5"], "d1h5"),
    "queen_f3":   (None, ["e2e4", "e7e5"], "d1f3"),
    "king_e2":    (None, ["e2e4", "e7e5"], "e1e2"),
    "bishop_c4":  (None, ["e2e4", "e7e5"], "f1c4"),
    "oo":         (None, ["e2e4", "e7e5", "g1f3", "g8f6", "f1c4", "f8c5"], "e1g1"),
    "ooo":        (None, ["d2d4", "d7d5", "b1c3", "b8c6", "c1f4", "c8f5", "d1d3", "d8d6"], "e1c1"),
    "oo_b":       (None, ["e2e4", "e7e5", "g1f3", "g8f6", "f1c4", "f8c5", "e1g1"], "e8g8"),
}


def _az(n):
    """the first n plies of the AlphaZero game (games/alphazero_stockfish8_...pgn) as the prelude, then ply n+1"""
    import chess.pgn
    g = chess.pgn.read_game(open(Path(__file__).resolve().parents[1] / "games" / "alphazero_stockfish8_2017_immortal_zugzwang.pgn"))
    mv = [m.uci() for m in g.mainline_moves()]
    return (None, mv[:n], mv[n])


CASES["az19"] = _az(18)           # ply 19 = white Rd1 (a normal rook move, the control for az26)
CASES["az26"] = _az(25)           # ply 26 = black O-O (the rook was 'not on f8 afterwards' twice at jaw mu 0.3)


def run(names, seed=7, offset=0.10, retries=3, verbose=False, cache=False):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    out = []
    for cname in names:
        fen, pre, mvu = CASES[cname]
        w = SimWorld(L, seed=seed, arm="long", offset_frac=offset, knight_tidy=True)
        w.reset_arms()
        mos = [Skills(w, k, log=(print if verbose else None)) for k in range(2)]
        pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
        pl.adjust = True
        b = chess.Board(fen) if fen else chess.Board()
        pl.reset(b)
        ck_f = Path.home() / ".cache/claude-scratch/release" / f"prelude_{cname}_{seed}_{offset}.pkl"      # dev cache of the board state after the prelude (--cache); final numbers run without it
        if cache and ck_f.exists():
            import pickle
            pl.restore(pickle.load(open(ck_f, "rb")))
            for u in pre:
                b.push(chess.Move.from_uci(u))
        else:
            for u in pre:
                r, _ = pl.play_with_retries(b, chess.Move.from_uci(u), retries)
                assert r.ok, (cname, u, r.phase, r.why)
                b.push(chess.Move.from_uci(u))
            if cache:
                import pickle
                ck_f.parent.mkdir(parents=True, exist_ok=True)
                pickle.dump(pl.checkpoint(), open(ck_f, "wb"))
        track = []                                   # (t, {piece: xy}) every tick, only for the pieces on the board that could move: all (cheap enough for 32 pieces)
        names_ = list(w.names)
        srv = [m.srv for m in mos]
        hooks = []
        for k_, s in enumerate(srv):
            def hook(s, k_=k_, w=w, names_=names_, track=track):
                track.append((s.t, {n: w.pos(n)[:2].copy() for n in names_}, float(s.q_cmd[5]) if s.q_cmd is not None else 0.0, k_))
            hooks.append(hook)
            s.hooks.append(hook)
        t0 = time.time()
        mv = chess.Move.from_uci(mvu)
        r = pl.play(b, mv)
        for s, hk in zip(srv, hooks):
            s.hooks.remove(hk)
        row = dict(case=cname, ok=r.ok, why=f"{r.phase}: {r.why}" if not r.ok else "", err=round(r.err_mm, 1), err_king=round(r.err_king_mm, 1) if r.err_king_mm == r.err_king_mm else None,
                   err_rook=round(r.err_rook_mm, 1) if r.err_rook_mm == r.err_rook_mm else None, touches=dict(r.touches), drag=dict(r.drag), disp=round(r.nontarget_max_disp_mm, 2), wall=round(time.time() - t0))
        row["slides"] = []                           # per release in the ply: (piece, release t, max shift mm until the next grasp of it / the end, time of the first >0.5 mm move after the release)
        evs = [e for e in r.events if e["piece"] and e["type"] in ("grasp", "release")]
        for i, e in enumerate(evs):
            if e["type"] != "release":
                continue
            T0 = e["t"] + pl.t_ply
            T1 = next((x["t"] + pl.t_ply for x in evs[i + 1:] if x["piece"] == e["piece"] and x["type"] == "grasp"), 1e9)
            seg, gmax = [], -1.0
            for (t_, p, g_, k_) in track:
                if t_ < T0 or t_ > T1 or k_ != e["arm"]:
                    continue
                gmax = max(gmax, g_)
                if g_ < gmax - 0.05 and t_ > T0 + 0.5:          # the next grasp's jaw closing: that push is the re-centring grasp itself, not the release
                    break
                seg.append((t_, p[e["piece"]]))
            if not seg:
                continue
            d = [(t_, float(np.linalg.norm(xy - seg[0][1]) * 1000)) for t_, xy in seg]
            first = next((t_ - T0 for t_, v in d if v > 0.5), None)
            row["slides"].append((e["piece"], round(T0, 1), round(max(v for _, v in d), 2), None if first is None else round(first, 2)))
        row["places"] = [x for m in mos for x in m.place_log][-4:]
        row["seat"] = [x for m in mos for x in m.seat_log][-4:]
        out.append(row)
        print(row, flush=True)
        del pl, mos, w
        import gc; gc.collect()
    return out


if __name__ == "__main__":
    a = sys.argv[1:]
    seed = int(a[a.index("--seed") + 1]) if "--seed" in a else 7
    off = float(a[a.index("--offset") + 1]) if "--offset" in a else 0.10
    nm = [x for x in a if x in CASES] or list(CASES)
    run(nm, seed, off, verbose="-v" in a, cache="--cache" in a)
