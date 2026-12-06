"""Record the demo clips (one trial each, 40 mm board, extended SO-101, wrist refinement + adjust ON) into ik_chess/demos/.
python scripts/make_demos.py [names...]    names: normal capture castle_k castle_q ep promo clock adjust
Each clip: Trace (qpos per frame) -> parallel render (threeq camera + overhead inset). Also writes <name>.json with the result."""
import json, sys, os
from pathlib import Path
import numpy as np, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.record import Trace, render_trace
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld

DEMOS = Path(__file__).resolve().parents[1] / "demos"
CASES = {
 "normal":   ("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1", "e7e5"),
 "capture":  ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2", "d5e4"),
 "castle_k": ("r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQ1RK1 b kq - 5 4", "e8g8"),
 "castle_q": ("r3kbnr/ppp1pppp/2nq4/3p1b2/3P1B2/2NQ4/PPP1PPPP/R3KBNR b KQkq - 0 1", "e8c8"),
 "ep":       ("rnbqkbnr/ppp1pppp/8/8/3pP3/8/PPPP1PPP/RNBQKBNR b KQkq e3 0 3", "d4e3"),
 "promo":    ("r2qkb1r/pP1npppp/2p2n2/3p4/8/8/p1PPPPPP/RNBQKBNR b KQkq - 0 8", "a2b1q"),
}


ARM = os.environ.get("IK_ARM", "short")
SQ = float(os.environ.get("IK_SQ", default_square(ARM)))
SUF = os.environ.get("IK_SUFFIX", {"short": "", "stock": "", "extended": "_ext"}.get(ARM, "_" + ARM))


def run(name, workers=4, seed=11, mode="wrist"):
    b = chess.Board(CASES[name][0]) if name in CASES else chess.Board("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1")
    L = layout_for(SQ, ARM, robot_white=b.turn, piece_set=os.environ.get("IK_SET", "polyhaven_staunton"))
    w = SimWorld(L, seed=seed, arm=ARM, knight_tidy=True)
    w.reset_arms()
    mo = Skills(w, 0)
    ref = Refiner(w)
    pl = Player(w, mo, mode, refiner=ref)
    pl.adjust = True
    pl.reset(b)
    tr = Trace(w, every=2)
    tr.attach_skills([mo])
    mo.trace = tr
    res = {}
    if name == "adjust":
        n = pl.sq2name["d7"]
        c = L.square_xy("d7")
        w.put(n, c + np.array([0.45 * L.square, 0.25 * L.square]), 0.7)
        import mujoco
        mujoco.mj_forward(w.m, w.d)
        for _ in range(100):
            mujoco.mj_step(w.m, w.d)
        before = float(np.linalg.norm(w.pos(n)[:2] - c) * 1000)
        pl.rk = 0
        pl.mo = pl.skills[0]
        tr.caption = "adjust: pawn d7 is 17 mm off-centre and rotated -> re-centre"
        pl.mo.leave_home()
        pl.maybe_adjust(n, "d7")
        pl.mo.go_home()
        pl.mo.flush()
        res = dict(before_mm=before, after_mm=float(np.linalg.norm(w.pos(n)[:2] - c) * 1000), log=pl.adjust_log)
    else:
        uci = CASES[name][1] if name in CASES else "e7e5"
        mv = chess.Move.from_uci(uci)
        tr.caption = f"{name}: {b.san(mv)}  ({'White' if b.turn else 'Black'} arm, wrist refinement + adjust)"
        r = pl.play(b, mv)
        res = dict(ok=r.ok, phase=r.phase, why=r.why, err_mm=r.err_mm, sim_s=r.sim_s, max_tilt=r.max_tilt, knocked=r.knocked,
                   adjusts=r.adjusts, refine=mo.refine_log, timeline=r.timeline)
    tr.hold(30)
    DEMOS.mkdir(exist_ok=True)
    npz = f"/tmp/ik_demo_{name}.npz"
    tr.save(npz)
    render_trace(npz, str(DEMOS / f"{name}{SUF}.mp4"), workers=workers)      # 1920x1080, 8x MSAA, CRF 18, 25 fps
    os.remove(npz)
    json.dump(res, open(DEMOS / f"{name}{SUF}.json", "w"), indent=1, default=float)
    print(name, json.dumps(res, default=float)[:300], flush=True)


if __name__ == "__main__":
    for n in (sys.argv[1:] or list(CASES) + ["adjust"]):
        run(n)
