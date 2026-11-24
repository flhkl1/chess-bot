"""play_game.py with the wrist locator instrumented: every locate() call is logged to $VISION_EVAL_JSONL with the believed-position error (guess),
the locator's error against ground truth (est; truth is used only for this scoring) and the fit score. Used by vision_regress.sh (issue #105).
  python ik_chess/scripts/vision_eval.py <play_game.py arguments>"""
import json, os, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); sys.path.insert(0, str(Path(__file__).resolve().parent))
from ik_chess import vision

out = open(os.environ["VISION_EVAL_JSONL"], "w")
orig = vision.WristLocator.locate


def locate(self, typ, white, guess, *a, **k):
    est, sc = orig(self, typ, white, guess, *a, **k)
    w = self.w
    cand = [n for n in w.names if w.white[n] == white and vision.Refiner.TYP[w.typ[n]] == typ]
    n0 = min(cand, key=lambda n: np.linalg.norm(w.pos(n)[:2] - np.asarray(guess)))
    tr = w.pos(n0)[:2]
    out.write(json.dumps(dict(typ=typ, white=bool(white), guess_err_mm=1000 * float(np.linalg.norm(np.asarray(guess) - tr)),
                              est_err_mm=1000 * float(np.linalg.norm(np.asarray(est) - tr)), score=float(sc))) + "\n")
    out.flush()
    return est, sc


vision.WristLocator.locate = locate
import play_game
sys.argv = ["play_game.py"] + sys.argv[1:]
play_game.main()
