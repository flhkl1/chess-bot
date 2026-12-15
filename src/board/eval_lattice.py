"""Held-out check of src/board/lattice.py on sets with labelled board corners. Meant to be run ONCE per frozen version of the detector.

  python eval_lattice.py --out DIR [--sets rig_overhead,rig_diagonal,chessred_test,fenit,chessq,kripner,video_test]

Rules (fixed before the first run, 2026-12-03):
  - an image whose longer side is over 1280 px is resized to 1280 (the detector is written for squares of 15 to 110 px);
  - right   = the detector says ok and every labelled corner has its own detected corner within 0.25 square;
  - wrong   = the detector says ok and that does not hold;
  - abstain = the detector does not say ok (its withheld answer is still compared, for information).
Sets: rig_* are the nov21 rig frames (canon/rig_nov21.py); the others are canon.test_items sets (public photos, other boards and cameras).
The detector was developed on the 68 overhead frames of the 2026-12-03 session only; none of these sets was looked at while writing it.
"""
import argparse
import hashlib
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "src", "pieces", "yolo", "canon"))
import lattice as L  # noqa: E402


def load(name):
    if name.startswith("rig_"):
        import rig_nov21

        return rig_nov21.items(name[4:])
    import canon as C

    return C.test_items(name)


def judge(det, gt):
    """(every labelled corner has its own detected corner, worst corner distance in squares)."""
    sq = np.mean([np.linalg.norm(gt[i] - gt[(i + 1) % 4]) for i in range(4)]) / 8
    D = np.linalg.norm(gt[:, None] - det[None], axis=2) / sq
    j = D.argmin(1)
    return len(set(j.tolist())) == 4, float(D[np.arange(4), j].max())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sets", default="rig_overhead,rig_diagonal,chessred_test,fenit,chessq,kripner,video_test")
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-side", type=int, default=1280)
    ap.add_argument("--tol", type=float, default=0.25)
    ap.add_argument("--save", type=int, default=12, help="overlays saved per set (evenly spaced)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    cv2.setNumThreads(2)
    sha = hashlib.sha1(open(os.path.join(HERE, "lattice.py"), "rb").read()).hexdigest()[:12]
    print("lattice.py", sha, flush=True)
    summary = {"lattice_sha1": sha, "max_side": a.max_side, "tol": a.tol, "sets": {}}
    for name in a.sets.split(","):
        items = load(name)
        keep = set(np.linspace(0, len(items) - 1, min(a.save, len(items))).astype(int).tolist()) if items else set()
        rows = []
        for n, it in enumerate(items):
            im = it.get("image")
            im = cv2.imread(it["path"]) if im is None else im
            gt = np.asarray(it["corners"], float)
            s = min(1.0, a.max_side / max(im.shape[:2]))
            if s < 1:
                im, gt = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA), gt * s
            sides = [float(np.linalg.norm(gt[i] - gt[(i + 1) % 4])) / 8 for i in range(4)]
            r = L.find(im)
            one, worst = judge(r["corners"], gt) if r["corners"] is not None else (False, None)
            good = bool(one and worst < a.tol)
            verdict = ("right" if good else "wrong") if r["ok"] else "abstain"
            rows.append({"id": it.get("id", n), "verdict": verdict, "withheld_right": bool(good and not r["ok"]), "worst_sq": worst, "why": r.get("why"),
                         "n_corners": r["n_corners"], "n_clear": r.get("n_clear"), "ms": r["ms"], "sq_min": min(sides), "sq_max": max(sides)})
            if n in keep:
                v = im.copy()
                cv2.polylines(v, [gt.astype(np.int32)], True, (0, 255, 255), 2)
                if r["corners"] is not None:
                    for i in range(9):
                        for p0, p1 in (([i, 0], [i, 8]), ([0, i], [8, i])):
                            p = cv2.perspectiveTransform(np.array([[p0, p1]], np.float64), r["H"])[0].astype(int)
                            cv2.line(v, tuple(p[0]), tuple(p[1]), (0, 255, 0) if r["ok"] else (0, 0, 255), 2)
                for q in r["pts"]:
                    cv2.circle(v, tuple(np.round(q).astype(int)), 3, (255, 0, 255), -1)
                cv2.putText(v, f"{name} {n}: {verdict} {r.get('why') or ''}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                f = 960 / max(v.shape[:2])
                cv2.imwrite(f"{a.out}/{name}_{n:05d}_{verdict}.jpg", cv2.resize(v, None, fx=f, fy=f), [cv2.IMWRITE_JPEG_QUALITY, 85])
        c = {k: sum(r["verdict"] == k for r in rows) for k in ("right", "wrong", "abstain")}
        tot = max(len(rows), 1)
        st = {"n": len(rows), **c, "right_pct": round(100 * c["right"] / tot, 1), "wrong_pct": round(100 * c["wrong"] / tot, 1), "abstain_pct": round(100 * c["abstain"] / tot, 1),
              "withheld_right": sum(r["withheld_right"] for r in rows),
              "abstain_why": {w: sum(r["verdict"] == "abstain" and r["why"] == w for r in rows) for w in sorted({r["why"] for r in rows if r["verdict"] == "abstain" and r["why"]})},
              "ms_median": round(float(np.median([r["ms"] for r in rows])), 1) if rows else None,
              "square_px_median": round(float(np.median([0.5 * (r["sq_min"] + r["sq_max"]) for r in rows])), 1) if rows else None,
              "images_with_a_side_outside_15_110_px": sum(r["sq_min"] < 15 or r["sq_max"] > 110 for r in rows),
              "right_worst_sq_median": round(float(np.median([r["worst_sq"] for r in rows if r["verdict"] == "right"])), 3) if c["right"] else None}
        summary["sets"][name] = st
        json.dump(rows, open(f"{a.out}/{name}_rows.json", "w"))
        print(name, json.dumps(st), flush=True)
    json.dump(summary, open(f"{a.out}/summary.json", "w"), indent=1)
    print("EVAL_DONE", flush=True)
