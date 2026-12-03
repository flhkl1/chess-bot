"""Held-out RIG test set: ingest real captures, label queue, split rule, scoring (percep, 2026-12-03, #9 #59 #400 E).

  ingest : photos + fens.txt (docs/USER_CHECKLIST.md 6.7 format: `name.jpg <FEN placement> <white side: bottom|top|left|right>`) + session tags
           + the board's 4 corners in the RAW image (a1,h1,h8,a8; from calibration or clicked) -> items.json for baseline_dump.py
           (rows: id, path, camera, corners, y, src='rig', video=session, label_source, set/board/lamp/lux/day, split).
  queue  : items.json -> label_ui queue.jsonl, labels PREFILLED from the FEN so the user confirms all 64 squares (tools/label_ui/run.sh);
           only boards confirmed with every square answered (not accept_all) may enter a gate number (label_source 'human_confirmed_prefill').
  split  : session = set|board|lamp|day. A SET is entirely train or entirely gate (CAPTURE_PLAN_REAL_RIG.md section 4): sorted set ids,
           numpy default_rng(0) permutation, first half train, second half gate; fewer than 2 sets -> everything is GATE (ties go to held-out,
           error_profile_for_percep_data.md). Never move a session after a model has seen the gate result.
  score  : baseline_dump.py dump (+ its items) -> exact boards, squares, per-mode errors, per-session table, Clopper-Pearson 95% bounds, and
           the gate number (boards with board score >= 0.99: failures / n, upper bound). Only split==gate and label_source human* rows count.
Smoke test: `rig_heldout.py score --dump OUT/base_B --src rig_overhead --all-splits` on the 24 existing overhead frames (labels = what the runner placed,
NOT human-verified: reported as provisional)."""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]

NAMES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]


def fen_to_y(fen):
    sym = {c: i + 1 for i, c in enumerate("PNBRQK")} | {c: i + 7 for i, c in enumerate("pnbrqk")}
    rows = fen.split(" ")[0].split("/")
    if len(rows) != 8:
        raise ValueError("fen needs 8 ranks: " + fen)
    y = [0] * 64
    for ri, row in enumerate(rows):
        r, f = 7 - ri, 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                y[r * 8 + f] = sym[ch]
                f += 1
        if f != 8:
            raise ValueError("bad rank: " + row)
    return y


def split_sets(sets):
    s = sorted(set(sets))
    if len(s) < 2:
        return {x: "gate" for x in s}
    perm = np.random.default_rng(0).permutation(len(s))
    half = len(s) // 2
    return {s[i]: ("train" if k < half else "gate") for k, i in enumerate(perm)}


def cmd_ingest(a):
    d = os.path.abspath(a.dir)
    corners = [[float(v) for v in p.split(",")] for p in a.corners.split(";")]
    assert len(corners) == 4, "corners: x,y;x,y;x,y;x,y (a1,h1,h8,a8, raw px)"
    sess = f"{a.set}|{a.board}|{a.lamp}|{a.day}"
    items = []
    for line in open(os.path.join(d, "fens.txt")):
        t = line.split()
        if len(t) < 2:
            continue
        y = fen_to_y(t[1])
        side = t[2] if len(t) > 2 else "bottom"
        if side != "bottom":
            k = {"left": 1, "top": 2, "right": 3}[side]  # rotate labels to the image's bottom=white convention is NOT done: corners must already be a1,h1,h8,a8 of the true board
            print(f"note: {t[0]} white side '{side}': corners must follow the true a1,h1,h8,a8 order", file=sys.stderr)
        items.append({"id": f"{sess}/{t[0]}", "path": os.path.join(d, t[0]), "camera": a.camera, "corners": corners, "y": y, "src": "rig", "video": sess,
                      "set": a.set, "board": a.board, "lamp": a.lamp, "lux": a.lux, "day": a.day, "label_source": a.label_source})
    json.dump(items, open(a.out, "w"), indent=0)
    print(f"{len(items)} boards -> {a.out}; session {sess}")


def cmd_split(a):
    items = json.load(open(a.items))
    if a.known:  # earlier items files: their sets keep their assignment
        for f in a.known:
            items = json.load(open(f)) + items
    sp = split_sets([x["set"] for x in items])
    for x in items:
        x["split"] = sp[x["set"]]
    out = [x for x in items if x["id"] in {y["id"] for y in json.load(open(a.items))}]
    json.dump(out, open(a.out, "w"), indent=0)
    print({s: sp[s] for s in sp})


def cmd_queue(a):
    items = json.load(open(a.items))
    with open(a.out, "w") as f:
        for it in items:
            f.write(json.dumps({"qid": it["id"], "image": it["path"], "corners": it["corners"], "sq": 0, "guesses": [], "labels": it["y"],
                                "note": f"prefilled from FEN ({it['label_source']}); confirm EVERY square, no accept_all", "group": it["video"]}) + "\n")
    print(f"queue with {len(items)} boards -> {a.out}; run: tools/label_ui/run.sh {a.out} <answers.jsonl>")


def cp(k, n, up=True):
    from scipy.stats import beta
    return float(beta.ppf(0.975, k + 1, n - k)) if n else float("nan")


def cmd_score(a):
    import baseline_report as br
    Z = dict(np.load(a.dump + ".npz"))
    meta = json.load(open(a.dump + ".meta.json"))
    items = {x["id"]: x for x in json.load(open(a.items))} if a.items else {}
    Z["_y"] = np.array([m["y"] for m in meta])
    for prefix in ("", "det_") if a.also_detected else ("",):
        pred = br.decode_all(Z, prefix, "lum")
        T = br.softmax(Z[prefix + "type"])
        score = np.exp(np.log(np.clip(T.max(-1), 1e-9, 1)).sum(1))
        keep = np.array([(a.src is None or m["src"] == a.src) and pred[i, 0] >= 0 for i, m in enumerate(meta)])
        prov = False
        for i, m in enumerate(meta):
            it = items.get(m["id"], {})
            sp = it.get("split", "gate" if items else "unsplit")
            ls = it.get("label_source", "provisional")
            if not a.all_splits and sp != "gate":
                keep[i] = False
            if not a.all_splits and ls not in ("human", "human_confirmed_prefill"):
                keep[i] = False
            prov = prov or (keep[i] and ls not in ("human", "human_confirmed_prefill"))
        idx = np.where(keep)[0]
        wrong = (pred != Z["_y"]).sum(1)
        n = len(idx)
        ex = int((wrong[idx] == 0).sum())
        sq = 1 - wrong[idx].sum() / (64 * max(n, 1))
        sure = idx[score[idx] >= 0.99]
        sf = int((wrong[sure] > 0).sum())
        print(f"[{'detected corners' if prefix else 'labelled corners'}] boards {n}: exact {ex} ({100 * ex / max(n, 1):.1f}%, 95% CI {100 * (1 - cp(n - ex, n)):.1f}..{100 * cp(ex, n):.1f}), "
              f"squares right {100 * sq:.2f}%; boards with score >= 0.99: {len(sure)}, wrong {sf}, upper 95% bound on wrong {100 * cp(sf, len(sure)):.1f}%"
              f"{'  (PROVISIONAL labels: not human-verified)' if prov or a.all_splits else ''}")
        sess = {}
        for i in idx:
            sess.setdefault(items.get(meta[i]["id"], {}).get("video", meta[i].get("video", "")), []).append(i)
        for s, ii in sorted(sess.items()):
            print(f"  session {s}: {len(ii)} boards, exact {sum(wrong[j] == 0 for j in ii)}, wrong squares {int(wrong[ii].sum())}")
        import failure_gallery as fg
        modes = {}
        for i in idx:
            for k in np.where(pred[i] != Z["_y"][i])[0]:
                mo = fg.mode_of(int(Z["_y"][i][k]), int(pred[i][k]))
                modes[mo] = modes.get(mo, 0) + 1
        print("  errors by mode:", dict(sorted(modes.items(), key=lambda x: -x[1])))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("ingest")
    p.add_argument("--dir", required=True)
    p.add_argument("--corners", required=True)
    p.add_argument("--set", required=True)
    p.add_argument("--board", required=True)
    p.add_argument("--lamp", required=True)
    p.add_argument("--lux", type=float, default=None)
    p.add_argument("--day", required=True)
    p.add_argument("--camera", default="overhead")
    p.add_argument("--label_source", default="typed_fen_unconfirmed", choices=["placement_log", "typed_fen_unconfirmed", "human_confirmed_prefill", "human"])
    p.add_argument("--out", required=True)
    p.set_defaults(f=cmd_ingest)
    p = sp.add_parser("split")
    p.add_argument("--items", required=True)
    p.add_argument("--known", nargs="*")
    p.add_argument("--out", required=True)
    p.set_defaults(f=cmd_split)
    p = sp.add_parser("queue")
    p.add_argument("--items", required=True)
    p.add_argument("--out", required=True)
    p.set_defaults(f=cmd_queue)
    p = sp.add_parser("score")
    p.add_argument("--dump", required=True)
    p.add_argument("--items", default=None)
    p.add_argument("--src", default=None)
    p.add_argument("--all-splits", action="store_true")
    p.add_argument("--also-detected", action="store_true")
    p.set_defaults(f=cmd_score)
    a = ap.parse_args()
    a.f(a)
