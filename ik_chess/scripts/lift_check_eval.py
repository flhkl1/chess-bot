#!/usr/bin/env python3
"""Evaluate ik_chess.real.lift_check on LOCAL wrist clips (never committed: they show people).

Clips: <clips>/<run>/<cycle>/f000.jpg ... (15 fps, 640x360 or larger, starting 1.5 s before the lift) + meta.json {t0, lift, ...}.
Labels (visual, nov21 wrist frames; see docs/lift_check.md): held after the lift in every cycle, except the empty carries 15:32 (queen squirted
out before the lift), 15:36 and 15:47 (jaw never closed), and 18:45 cycle c4 from +0.5 s (black piece dropped at the lift). 18:45 c1 after +1.8 s and
c4 in +0.2..+0.5 s are unlabelled (blurred / transition) and left out.

Samples: one per frame whose time is 0.3..2.0 s after the lift; each uses the 3 frames i, i-5, i-10 (the same as the hook).
Split by RUN: TRAIN fits the threshold (best balanced accuracy), TEST is evaluated with it; leave-one-run-out refits on all other runs.

usage: lift_check_eval.py CLIPS_DIR [--fit] [--threshold T]
"""
from __future__ import annotations

import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))      # ik_chess/
from real import lift_check as L      # noqa: E402

FPS = 15.0
D = int(os.environ.get("LIFT_D", "0")) or None
TRAIN = {"20261121_153648", "20261121_160131", "20261121_161132", "20261121_161249", "20261121_161733", "20261121_184503"}
D = D or round(L.FRAME_GAP_S * FPS)       # frames between the frames of a pair (LIFT_D overrides, for the frame-gap comparison)
SESSION = lambda run: {"15": "15:xx", "16": "16:xx", "18": "18:xx"}[run[9:11]]      # noqa: E731


def label(run, cyc, rel):
    r = run[9:13]
    if r in ("1532", "1536", "1547"):
        return 0
    if r == "1845":
        if cyc == "c4":
            return 0 if rel >= 0.5 else (None if rel >= 0.2 else 1)
        if cyc == "c1":
            return 1 if rel <= 1.8 else None
    return 1


def samples(clips):
    out = []
    for cd in sorted(glob.glob(os.path.join(clips, "*", "c*"))):
        run, cyc = cd.split(os.sep)[-2:]
        meta = json.load(open(os.path.join(cd, "meta.json")))
        import cv2
        files = sorted(glob.glob(os.path.join(cd, "f*.jpg")))
        imgs = [L.prepare(cv2.imread(f)) for f in files]
        for i in range(2 * D, len(imgs)):
            rel = meta["t0"] + i / FPS - meta["lift"]
            if not 0.3 <= rel <= 2.0:
                continue
            lab = label(run, cyc, rel)
            if lab is None:
                continue
            score, bg, _ = L.score_prepared([imgs[i - 2 * D], imgs[i - D], imgs[i]])
            out.append(dict(run=run, cyc=cyc, frame=i, rel=round(rel, 2), held=lab, score=score, bg=bg, train=run in TRAIN))
    return out


def fit(S):
    best, ties = -1.0, []
    for th in np.arange(0.1, 0.9, 0.01):
        d = [x for x in S if x["bg"] <= L.BG_STILL]
        tp = sum(x["score"] > th and x["held"] for x in d); fn = sum(x["score"] <= th and x["held"] for x in d)
        fp = sum(x["score"] > th and not x["held"] for x in d); tn = sum(x["score"] <= th and not x["held"] for x in d)
        ba = (tp / max(1, tp + fn) + tn / max(1, tn + fp)) / 2
        if ba > best + 1e-9:
            best, ties = ba, [float(th)]
        elif abs(ba - best) <= 1e-9:
            ties.append(float(th))
    return round(float(np.median(ties)), 2)      # the middle of the best-balanced-accuracy range (not its edge)


def confusion(S, th):
    c = dict(tp=0, fn=0, fp=0, tn=0, undetermined=0)
    wrong = []
    for x in S:
        v = L.decide(x["score"], x["bg"], th)
        if v is None:
            c["undetermined"] += 1
        elif v and x["held"]:
            c["tp"] += 1
        elif v:
            c["fp"] += 1; wrong.append((x, "false hold"))
        elif x["held"]:
            c["fn"] += 1; wrong.append((x, "missed hold"))
        else:
            c["tn"] += 1
    return c, wrong


def pr(c):
    p = c["tp"] / (c["tp"] + c["fp"]) if c["tp"] + c["fp"] else float("nan")
    r = c["tp"] / (c["tp"] + c["fn"]) if c["tp"] + c["fn"] else float("nan")
    s = c["tn"] / (c["tn"] + c["fp"]) if c["tn"] + c["fp"] else float("nan")
    return p, r, s


def show(name, S, th):
    c, wrong = confusion(S, th)
    p, r, s = pr(c)
    print(f"{name:28s} held={sum(x['held'] for x in S):3d} empty={sum(1 - x['held'] for x in S):3d} TP={c['tp']:3d} FN={c['fn']:3d} FP={c['fp']:3d} TN={c['tn']:3d} undet={c['undetermined']}  precision={p:.3f} recall={r:.3f} specificity={s:.3f}")
    return wrong


def main(argv):
    clips = argv[1]
    S = samples(clips)
    tr = [x for x in S if x["train"]]
    th = float(argv[argv.index("--threshold") + 1]) if "--threshold" in argv else (fit(tr) if "--fit" in argv else L.HELD_THRESHOLD)
    print(f"threshold {th} (module HELD_THRESHOLD {L.HELD_THRESHOLD}; train-fitted {fit(tr)}); samples {len(S)}")
    show("TRAIN runs", tr, th)
    wrong = show("TEST runs (held out)", [x for x in S if not x["train"]], th)
    show("ALL (pooled)", S, th)
    print("-- per session (a session with one class has only recall or only specificity)")
    for ses in ("15:xx", "16:xx", "18:xx"):
        show(f"session {ses}", [x for x in S if SESSION(x["run"]) == ses], th)
    print("-- leave-one-run-out (threshold refit on the other runs)")
    pooled = dict(tp=0, fn=0, fp=0, tn=0, undetermined=0)
    lw = []
    for run in sorted({x["run"] for x in S}):
        rest = [x for x in S if x["run"] != run]
        t = fit(rest)
        c, w = confusion([x for x in S if x["run"] == run], t)
        lw += w
        for k in pooled:
            pooled[k] += c[k]
        print(f"  {run} thr {t:.2f}  " + " ".join(f"{k}={v}" for k, v in c.items()))
    p, r, s = pr(pooled)
    print(f"LOO pooled {pooled} precision={p:.3f} recall={r:.3f} specificity={s:.3f}")
    print("-- misclassified, TEST split (run cycle frame rel_s reason score):")
    for x, why in wrong:
        print(f"  {x['run']} {x['cyc']} f{x['frame']:03d} {x['rel']:+.2f}s {why} score={x['score']:.2f}")
    print("-- misclassified, leave-one-run-out:")
    for x, why in lw:
        print(f"  {x['run']} {x['cyc']} f{x['frame']:03d} {x['rel']:+.2f}s {why} score={x['score']:.2f}")


if __name__ == "__main__":
    main(sys.argv)
