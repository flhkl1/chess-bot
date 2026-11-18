"""Evaluate exact named camera poses (lens position + aim) with the same metrics as the sweep, plus arm and accuracy lookups.
python final_cams.py OUT.json   (candidates are listed in CANDIDATES; edit there)"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import acc_curve
import arm_sweep
from analyze import summarize
from fit import in_frame, prism
from geom import BOARD_CY, BOARD_TOP, F, H, K, W, Cam, KRIPNER, board_corners_px, pose_from_corners
from render import build_scene, occlusion
from sweep import CODE, geometry

CENTRE = (0.0, BOARD_CY, BOARD_TOP)
CANDIDATES = {}   # name -> dict(C=(x,y,z) mm, look_at=(x,y,z) mm); filled by candidates.json if present


def evaluate(name, C, look_at, king=63.0, positions=None, n_pos=300):
    cam = Cam(C, look_at)
    items_cols = {k: [] for k in ("pos", "type", "vis", "head", "base", "f", "r")}
    for pi, pos in enumerate(positions[:n_pos]):
        items = build_scene([tuple(p) for p in pos["pieces"]], king)
        for it, o in zip(items, occlusion(items, cam, K)):
            for k, v in (("pos", pi), ("type", CODE[it["ch"].upper()]), ("vis", o["vis"]), ("head", o["head"]), ("base", o["base"]), ("f", it["f"]), ("r", it["r"])):
                items_cols[k].append(v)
    tmp = Path("/tmp") / f"_cand_{name}.npz"
    np.savez(tmp, **{k: np.array(v, dtype=np.float32 if k in ("vis", "head", "base") else np.int32) for k, v in items_cols.items()})
    s = summarize(tmp)
    tmp.unlink()
    g = geometry(cam, np.linalg.norm(np.asarray(C) - np.array(CENTRE)))
    e, a = pose_from_corners(board_corners_px(cam), W, H, F)
    g.update(name=name, king_mm=king, lens=list(map(float, C)), look_at=list(map(float, look_at)), elev_pose=e, az_pose=a,
             in_frame_real_lens=bool(in_frame(cam, prism(king), margin=0.02)))
    fr = np.c_[items_cols["f"], items_cols["r"]]
    g.update(s)
    g["arm"] = arm_sweep.arm_metrics(cam, fr)
    g["acc_hard"] = [float(x) for x in acc_curve.curve(e, "hard")]
    g["acc_easy"] = [float(x) for x in acc_curve.curve(e, "easy")]
    return g


if __name__ == "__main__":
    arm_sweep.init()
    positions = json.load(open("results/pieces/camera/positions.json"))
    cands = dict(CANDIDATES)
    import os
    if "BOARD_CELL" not in os.environ:
        cands["kripner"] = dict(C=KRIPNER["t"], look_at=KRIPNER["look_at"])
    p = Path(sys.argv[2] if len(sys.argv) > 2 else "results/pieces/camera/candidates.json")
    if p.exists():
        cands.update(json.load(open(p)))
    out = [evaluate(n, c["C"], c["look_at"], c.get("king", 63.0), positions) for n, c in cands.items()]
    json.dump(out, open(sys.argv[1], "w"), indent=1)
    for g in out:
        print(g["name"], "elev %.1f az %.0f" % (g["elev_pose"], g["az_pose"]), "vis %.3f lt80 %.3f lost %.3f" % (g["vis_mean"], g["lt80"], g["lost"]),
              "hard %.0f easy %.1f" % (g["acc_hard"][0], g["acc_easy"][0]), "arm READY sq>50 %.3f HOME %.3f" % (g["arm"]["READY"]["sq_hidden_gt50"], g["arm"]["HOME"]["sq_hidden_gt50"]), "clear %.0f" % g["arm"]["lens_to_swept_mm"])
