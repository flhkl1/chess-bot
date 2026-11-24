"""Periodic board check bench: locate_pieces on sim scenes with random 0-10 mm offsets on random pieces (metrology_render.py ... :1280::12).
CPU only (dibs).   python metrology_locate_eval.py OUT.json CASE.pkl.gz ... [--profile est|true]
`--profile est`: the scene profile measured at setup on ANOTHER scene of the same set (data/ev4, bias + king floor + knight envelope applied);
`--profile true`: the exact profile of the set (isolates the localisation error from the profile error).
Report:   python metrology_locate_eval.py --report OUT_A.json OUT_B.json ...   -> prints the accuracy table and writes locate_summary.json next to the first file."""
import glob
import json
import sys
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrology_sim as MS                                          # noqa: E402
from ik_chess import piece_sets as PS                               # noqa: E402
from scene_metrology import board as B, locate as LC, profile as PR    # noqa: E402


def true_profile(set_name):
    g = PS.ground_truth(set_name)
    pcs = {}
    for L, p in g["pieces"].items():
        r = np.array(p["slice_radii_m"])
        n = len(r)
        pcs[L] = dict(height=p["height_m"], profile=[[(i + 0.5) * p["dz_m"], float(r[i])] for i in range(n)])
    return dict(pieces=pcs)


def est_profile(set_name):
    fs = sorted(glob.glob(str(ROOT / "results" / "scene_metrology" / "data" / "ev4" / f"{set_name}_*scene_profile.json")))
    fs = [f for f in fs if "e8," not in Path(f).name] or fs
    prof = json.load(open(fs[0]))
    return PR.king_floor(PR.apply_bias(PR.knight_envelope(prof), json.load(open(ROOT / "src" / "robot" / "scene_metrology" / "bias.json"))))


def run(files, mode):
    recs = []
    for f in files:
        c = MS.load_case(f)
        bm, binfo = B.refine_board(c.images, c.cams_est, c.corners_px, c.size)
        prof = true_profile(c.set_name) if mode == "true" else est_profile(c.set_name)
        est = LC.locate_pieces(c.images, c.cams_est, bm, prof, chess.Board(), c.size, corner_px=c.corners_px)
        if "_meta" in est and "error" in est["_meta"]:
            continue
        S = c.gt["square_mm"]
        # truth from the actual piece positions (the sim's piece_start names are not the squares setup() put the pieces on): square = the one under the base
        pos, toff = {}, {}
        for n, g in c.gt["pieces"].items():
            if g["square"] is None:
                continue
            xy = np.array(g["pos_mm"][:2])
            sq = c.L.square_of_xy(xy / 1000.0)
            if sq is None:
                continue
            pos[sq] = xy
            toff[sq] = xy - np.array(c.L.square_xy(sq)) * 1000
        for sq, e in est.items():
            if sq.startswith("_"):
                continue
            if sq not in toff:
                continue
            t = toff[sq]
            nb = sum(1 for o, p in pos.items() if o != sq and np.linalg.norm(p - pos[sq]) < 1.6 * S)
            recs.append(dict(case=Path(f).name, set=c.set_name, style=c.style, mode=mode, sq=sq, letter=e["letter"], colour=e["colour"], rank=int(sq[1]), true=t.tolist(),
                             est=[e["dx_mm"], e["dy_mm"]], err=[e["dx_mm"] - t[0], e["dy_mm"] - t[1]], true_mag=float(np.hypot(*t)), est_mag=e["magnitude_mm"],
                             sigma=e["sigma_mm"], conf=e["conf"], flagged=e["off_centre"], valid=e["valid_rays"], resid=e["resid_px"], neighbours=nb))
        print(Path(f).name, len(recs), flush=True)
    return recs


def report(files):
    R = [r for f in files for r in json.load(open(f))]
    err = np.array([np.hypot(*r["err"]) for r in R])
    tm = np.array([r["true_mag"] for r in R])
    fl = np.array([r["flagged"] for r in R])
    out = dict(n=len(R), mode=sorted({r["mode"] for r in R}))
    out["err_median"], out["err_p95"], out["err_rms"] = float(np.median(err)), float(np.percentile(err, 95)), float(np.sqrt(np.mean(err ** 2)))
    big, small = tm > 3.0, tm < 1.5
    out["n_off_gt3"], out["detect_gt3"] = int(big.sum()), float(fl[big].mean()) if big.any() else None
    out["n_small_lt1p5"], out["false_alarm_lt1p5"] = int(small.sum()), float(fl[small].mean()) if small.any() else None
    for lo, hi in ((0, 1.5), (1.5, 3), (3, 6), (6, 10.5)):
        m = (tm >= lo) & (tm < hi)
        out[f"err_median_true_{lo}_{hi}"] = float(np.median(err[m])) if m.any() else None
        out[f"flag_rate_true_{lo}_{hi}"] = float(fl[m].mean()) if m.any() else None
    by = {}
    for key, fn in (("letter", lambda r: r["letter"]), ("rank_group", lambda r: "back rank" if r["rank"] in (1, 8) else ("pawn rank" if r["rank"] in (2, 7) else "other")),
                    ("neighbours", lambda r: "<=3" if r["neighbours"] <= 3 else (">=6" if r["neighbours"] >= 6 else "4-5")), ("colour", lambda r: r["colour"])):
        g = {}
        for r, e in zip(R, err):
            g.setdefault(fn(r), []).append(e)
        by[key] = {k: dict(n=len(v), median=float(np.median(v)), p95=float(np.percentile(v, 95))) for k, v in sorted(g.items())}
    out["by"] = by
    conf = np.array([r["conf"] for r in R])
    out["by_conf"] = {f"{lo}-{hi}": dict(n=int(((conf >= lo) & (conf < hi)).sum()), median=float(np.median(err[(conf >= lo) & (conf < hi)])) if ((conf >= lo) & (conf < hi)).any() else None)
                      for lo, hi in ((0, 0.5), (0.5, 0.7), (0.7, 0.85), (0.85, 1.01))}
    sg = np.array([r["sigma"] for r in R])
    out["coverage"] = dict(within_1sigma=float(np.mean(err < sg)), within_2sigma=float(np.mean(err < 2 * sg)), median_sigma=float(np.median(sg)))
    out["thresholds"] = {str(t): dict(detect_gt3=float(np.mean(np.array([np.hypot(*r["est"]) for r in R])[big] > t)), false_alarm_lt1p5=float(np.mean(np.array([np.hypot(*r["est"]) for r in R])[small] > t)))
                         for t in (2.0, 2.5, 3.0, 3.5, 4.0)}
    json.dump(out, open(Path(files[0]).with_name("locate_summary.json"), "w"), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "--report":
        report(a[1:])
    else:
        mode = a[a.index("--profile") + 1] if "--profile" in a else "est"
        files = [x for x in a[1:] if x.endswith(".pkl.gz")]
        json.dump(run(files, mode), open(a[0], "w"))
