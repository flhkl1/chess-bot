"""How marginal is the release-slide prelude (tests/test_release_slide.py, e2e4, long arm, 57 mm board)? Plays it with the NUMERIC solver whose joint results are perturbed by a deterministic jitter of a given amplitude and salt,
and reports success per (amplitude, salt) (#367, diagnosis of the numba gate failure: if some jitters of 1e-12 rad also fail the move, the scenario is marginal, not the numba solver biased).
usage: jitter_scan.py UCI AMP SALT0 SALT1     e.g. e2e4 1e-12 0 8"""
import os
import sys
import zlib
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

from ik_chess.arm import Kin  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

uci, amp, s0, s1 = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
MODE = sys.argv[5] if len(sys.argv) > 5 else "out"          # "out": perturb the returned joints; "in": perturb the SEED q0 before solving (changes the whole iteration path, as a different rounding does)
NUMERIC = getattr(Kin, "solve_numeric", None) or Kin.solve
for salt in range(s0, s1):
    def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4, salt=salt):
        if MODE == "in" and amp > 0:
            seed = zlib.crc32(np.asarray(p, float).tobytes() + np.asarray(q0, float).tobytes() + np.float64(yaw_j).tobytes() + bytes([salt % 256]))
            q0 = np.asarray(q0, float) + np.random.default_rng(seed).uniform(-1.0, 1.0, len(q0)) * amp
        q, e, te, h = NUMERIC(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        if amp > 0 and MODE == "out":
            seed = zlib.crc32(np.asarray(p, float).tobytes() + np.asarray(q0, float).tobytes() + np.float64(yaw_j).tobytes() + bytes([salt % 256]))
            q = q + np.random.default_rng(seed).uniform(-1.0, 1.0, 5) * amp
        return q, e, te, h
    Kin.solve = solve
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    r, _ = pl.play_with_retries(b, chess.Move.from_uci(uci), 3)
    Kin.solve = NUMERIC
    print(f"{uci} {MODE} amp {amp:g} salt {salt}: ok {r.ok} {'' if r.ok else str(getattr(r, 'why', ''))[:90]}", flush=True)
    del w, mos, pl
