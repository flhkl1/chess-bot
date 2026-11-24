"""#141: first moves from home across base heights (0-110 mm in 10 mm steps) on the long and the stock arm, through the dynamic sim (servo model, tracking monitor, torque limits).
    python height_sweep.py ARM RAISE_MM [--moves e2e4,g1f3,d2d4]     ARM = long | stock
The long arm uses the simul-rail R / stop 0 scene (departure_sweep.build); the stock arm the plain layout at 30.9 mm squares. One row per move: ok, phase, why."""
import argparse, json, os, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "src"), str(Path(__file__).resolve().parent)]
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld

MOVES = {"e2e4": "e2e4", "g1f3": "g1f3", "d2d4": "d2d4", "b1c3": "b1c3", "e7e5": "e7e5", "b8c6": "b8c6", "g8f6": "g8f6"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("arm"); ap.add_argument("raise_mm", type=float); ap.add_argument("--moves", default="")
    a = ap.parse_args()
    a.moves = a.moves or ("e7e5,b8c6,g8f6" if a.arm == "stock" else "e2e4,g1f3,d2d4")
    for mv in a.moves.split(","):
        b = chess.Board()
        t0 = time.time()
        if a.arm == "stock":              # the team's stock rig (calib/ik_real.json), planned in the twin's dynamic sim (plan.ok False = the sim froze / refused the plan)
            from real.boardlayout import load_model
            from real.config import Config
            from real.session import DRY, Session
            cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
            cfg.setup = dict(cfg.setup)
            cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
            cfg.setup["arm_raise"] = a.raise_mm * 1e-3
            s_ = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *x, **k: None)
            bd = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")        # the stock rig plays Black
            try:
                plan = s_.twin.plan_move(bd, chess.Move.from_uci(MOVES[mv]), s_._sim_q.copy(), None)
                ok, phase, why = bool(plan.ok), "", str(plan.why)[:160]
            except Exception as e:      # noqa: BLE001
                ok, phase, why = False, "exception", repr(e)[:160]
            print("ROW " + json.dumps(dict(arm=a.arm, raise_mm=a.raise_mm, move=mv, ok=ok, phase=phase, why=why, wall_s=round(time.time() - t0))), flush=True)
            del s_
            import gc; gc.collect()
            continue
        import departure_sweep as D
        L, _ = D.build(chess.STARTING_FEN, a.raise_mm)
        w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
        w.setup(b)
        w.reset_arms()
        mo = Skills(w, 0, log=None)
        pl = Player(w, mo, "oracle")
        pl.reset(b)
        try:
            r = pl.play(b, chess.Move.from_uci(MOVES[mv]))
            ok, phase, why = bool(r.ok), r.phase, str(r.why)[:160]
        except Exception as e:      # noqa: BLE001
            ok, phase, why = False, "exception", repr(e)[:160]
        print("ROW " + json.dumps(dict(arm=a.arm, raise_mm=a.raise_mm, move=mv, ok=ok, phase=phase, why=why, wall_s=round(time.time() - t0))), flush=True)
        del w, mo, pl
        import gc; gc.collect()


if __name__ == "__main__":
    main()
