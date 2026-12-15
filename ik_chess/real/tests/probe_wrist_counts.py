"""TEMPORARY probe (#602): corners found per candidate check pose on the GitHub runner (osmesa). Deleted right after the run."""
import os
import sys
from pathlib import Path

import chess
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_wrist_calib_sim as T  # noqa: E402
WC = T.WC


def test_probe(tmp_path):
    from real.boardlayout import load_model
    from real.config import Config
    from real.twin import Twin
    os.chdir(T.ROOT)
    cfg = Config.load(str(T.CFG))
    bm = load_model(cfg.board_model)
    wb, _ = WC.make_wb(cfg, bm)
    planner = Twin(cfg, bm)
    nominal = wb.mount.copy()
    true = nominal @ WC.mount_delta(T.TRUE_DELTA)
    rend = T.Renderer(bm, wb.K, (1280, 720))
    board = chess.Board(WC.EMPTY_FEN)
    for h in (170, 190):
        for sq in [f + r for r in "3456" for f in "cdef"]:
            for turn in (0, 90):
                spec = (sq, h, turn)
                got = None
                for s, q in WC.walk(planner, board, [spec], planner.ready_q(), lambda p, lock: np.asarray(p.traj[-1], float)):
                    got = q
                if got is None:
                    print(f"PROBE {h} {sq} {turn:+d} unreachable", flush=True)
                    continue
                wb.mount = true
                Tm = wb.cam_pose(np.asarray(got, float)[:5])
                cv2.imwrite(str(tmp_path / "p.png"), cv2.cvtColor(rend(Tm), cv2.COLOR_RGB2BGR))
                d = [dict(square=sq, height_mm=h, turn_deg=turn, q=[float(v) for v in got[:5]], image="p.png")]
                st = WC.stats(wb, bm, WC.detect(wb, d, tmp_path))
                wb.mount = nominal
                print(f"PROBE {h} {sq} {turn:+d} corners {st['n_corners']} px {st['median_px']}", flush=True)
