"""Solve the fast mover's grasp IK for every square of this board once (fastmove.warm_squares), in parallel, and save it where the match
loads it (calib/fast_ik_memo_long.pkl): the first visit to a square then plans in ~0.3 s instead of up to 4 s. Re-run after any change to
the config, the board model or the joint residuals (the file is keyed to them). Nothing moves.
Usage: scripts/long_arm/ik_py.sh scripts/long_arm/fast_warm.py [workers]"""
import sys, time
from multiprocessing import Pool
sys.path.insert(0, "ik_chess"); sys.path.insert(0, "src/robot")
from real import paths  # noqa
import chess

CFG, OUT = "calib/ik_real_long.json", "calib/fast_ik_memo_long.pkl"


def work(squares):
    import os, tempfile
    d = tempfile.mkdtemp(prefix='fw_'); os.environ['TMPDIR'] = d; tempfile.tempdir = d      # one mesh cache per worker (Jack's branch lacks main's race fix)
    from real.config import Config
    from real.boardlayout import load_model
    from real.twin import Twin
    import real.fastmove as FM
    cfg = Config.load(CFG)
    tw = Twin(cfg, load_model(cfg.board_model))
    n = FM.warm_squares(tw, squares)
    return n, dict(FM._IK_MEMO)


if __name__ == "__main__":
    k = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    sq = list(chess.SQUARE_NAMES)
    chunks = [sq[i::k] for i in range(k)]
    t0 = time.time()
    with Pool(k) as pool:
        res = pool.map(work, chunks)
    import real.fastmove as FM
    from real.config import Config
    for _, m in res:
        FM._IK_MEMO.update(m)
    key = FM.memo_key(Config.load(CFG))
    FM.save_memo(OUT, key)
    print(f"{len(FM._IK_MEMO)} grasp IK entries ({sum(n for n, _ in res)} solvable) in {time.time() - t0:.0f} s -> {OUT} (key {key})")
