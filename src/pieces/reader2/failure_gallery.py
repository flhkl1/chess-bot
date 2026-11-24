"""Failure gallery: every reader error on labelled boards, grouped into failure modes, as captioned slides for the user (feh) plus a
review queue of confident errors (the user may find a label slip). Emitted by every evaluation round (standing loop, 2026-11-23).

  python failure_gallery.py --set NAME=EVAL_BASE:ITEMS_JSON[:src1,src2] [--set ...] [--calib calib.json] --out DIR [--per_slide 12]

EVAL_BASE is an eval13.py dump (EVAL_BASE.npz with `logits` (N,64,13) in chess square order, EVAL_BASE.meta.json); ITEMS_JSON the items file
it was run on (path, corners a1,h1,h8,a8, y with -1 = hidden/unlabelled square, which is skipped). Modes (priority order, mutually exclusive):
  side_flip         right piece type, wrong colour
  pawn_to_bishop    true pawn read as a bishop (either colour)
  qkb_mixup         queen / king / bishop confused with another of the three
  dark_to_king      black rook / bishop / queen read as a king
  piece_read_empty  a piece read as empty
  empty_read_piece  an empty square read as a piece
  other_type        any other wrong type
Rate = errors / squares that could produce that error (side_flip, piece_read_empty, other_type: occupied squares; pawn_to_bishop: true pawns;
qkb_mixup: true Q,K,B; dark_to_king: true r,b,q; empty_read_piece: empty squares). Each error also carries tags: small board (< 22 px per
square), far half of the picture, glare (> 12% near-saturated pixels in the crop).
Outputs in DIR: 00_overview.png, NN_<mode>.png (one slide per mode, ordered by count), captions/<slide file name>.png.txt (the name feh looks for: image name including its extension), errors.json,
review_queue.jsonl ({"board": file name, "sq": 0-63 a1=0, "reader": class id, "p": top prob} for errors with p >= 0.9), overview.md."""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))

NAMES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
MODES = ["side_flip", "pawn_to_bishop", "qkb_mixup", "dark_to_king", "piece_read_empty", "empty_read_piece", "other_type"]


def softmax(x):
    e = np.exp(x - x.max(-1, keepdims=True))
    return e / e.sum(-1, keepdims=True)


def ptype(c):
    return 0 if c == 0 else (c if c <= 6 else c - 6)


def mode_of(y, p):
    ty, tp = ptype(y), ptype(p)
    if y == 0:
        return "empty_read_piece"
    if p == 0:
        return "piece_read_empty"
    if ty == tp:
        return "side_flip"
    if ty == 1 and tp == 3:
        return "pawn_to_bishop"
    if ty in (3, 5, 6) and tp in (3, 5, 6):
        return "qkb_mixup"
    if y >= 7 and ty in (4, 3, 5) and tp == 6:
        return "dark_to_king"
    return "other_type"


def denom_mask(mode, Y):
    ty = np.where(Y <= 6, Y, Y - 6)
    if mode == "pawn_to_bishop":
        return (Y > 0) & (ty == 1)
    if mode == "qkb_mixup":
        return (Y > 0) & np.isin(ty, (3, 5, 6))
    if mode == "dark_to_king":
        return (Y >= 7) & np.isin(ty, (3, 4, 5))
    if mode == "empty_read_piece":
        return Y == 0
    return Y > 0


def square_geometry(corners):
    """homography board (square units) -> image px, and function giving centre px + local square size px for index k."""
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), np.float32(corners))

    def proj(pts):
        return cv2.perspectiveTransform(np.float32(pts).reshape(1, -1, 2), H)[0]

    def info(k):
        f, r = k % 8, k // 8
        c = proj([[f + .5, r + .5]])[0]
        q = proj([[f, r], [f + 1, r], [f + 1, r + 1], [f, r + 1]])
        s = float(np.mean([np.linalg.norm(q[i] - q[(i + 1) % 4]) for i in range(4)]))
        return c, s, q
    return info


def crop_square(im, c, s):
    h, w = im.shape[:2]
    x0, x1 = int(c[0] - 1.1 * s), int(c[0] + 1.1 * s)
    y0, y1 = int(c[1] - 2.6 * s), int(c[1] + 0.8 * s)
    pad = lambda v, lo, hi: max(lo, min(hi, v))  # noqa: E731
    cr = im[pad(y0, 0, h):pad(y1, 0, h), pad(x0, 0, w):pad(x1, 0, w)]
    if cr.size == 0:
        cr = np.zeros((10, 10, 3), np.uint8)
    return cr


def collect(sets, calib):
    T, b = 1.0, np.zeros(13)
    if calib:
        c = json.load(open(calib))["T_plus_class_bias"]
        T, b = c["T"], np.array(c["bias"])
    errs, totals = [], {m: 0 for m in MODES}
    nsq = nboards = 0
    for spec in sets:
        name, rest = spec.split("=", 1)
        parts = rest.split(":")
        base, items_path = parts[0], parts[1]
        keep = set(parts[2].split(",")) if len(parts) > 2 else None  # optional src filter
        Z = np.load(base + ".npz")["logits"]
        meta = json.load(open(base + ".meta.json"))
        items = {x["id"]: x for x in json.load(open(items_path))}
        P = softmax(Z / T + b)
        pred, top = P.argmax(-1), P.max(-1)
        for i, m in enumerate(meta):
            it = items[m["id"]]
            if keep is not None and it.get("src") not in keep:
                continue
            y = np.array(it["y"])
            valid = y >= 0
            nboards += 1
            nsq += int(valid.sum())
            for mode in MODES:
                totals[mode] += int((denom_mask(mode, y) & valid).sum())
            info = square_geometry(it["corners"])
            _, s_mid, _ = info(27)
            ys = np.array([info(k)[0][1] for k in range(64)])
            for k in np.where(valid & (pred[i] != y))[0]:
                c, s, quad = info(int(k))
                errs.append({"set": name, "board": os.path.basename(it["path"]), "path": it["path"], "board_id": m["id"], "sq": int(k),
                             "square": "abcdefgh"[k % 8] + str(k // 8 + 1), "label": NAMES[y[k]], "label_id": int(y[k]), "reader": NAMES[pred[i, k]],
                             "reader_id": int(pred[i, k]), "p": float(top[i, k]), "mode": mode_of(int(y[k]), int(pred[i, k])),
                             "small_board": bool(s_mid * 1.0 < 22), "far": bool(c[1] < np.median(ys)), "sq_px": round(s, 1), "corners": it["corners"]})
    return errs, totals, nboards, nsq


def add_glare(errs):
    cache = {}
    for e in errs:
        im = cache.get(e["path"])
        if im is None:
            cache.clear()
            im = cache[e["path"]] = cv2.imread(e["path"])
        info = square_geometry(e["corners"])
        c, s, _ = info(e["sq"])
        cr = cv2.cvtColor(crop_square(im, c, s), cv2.COLOR_BGR2GRAY)
        e["glare"] = bool((cr > 245).mean() > 0.12)


def cell(e, im, size=(150, 200), thumb_w=150):
    c, s, quad = square_geometry(e["corners"])(e["sq"])
    cr = cv2.resize(crop_square(im, c, s), size)
    th = im.copy()
    cv2.polylines(th, [quad.astype(np.int32)], True, (0, 0, 255), max(2, im.shape[1] // 250))
    sc = thumb_w / th.shape[1]
    th = cv2.resize(th, (thumb_w, max(1, int(th.shape[0] * sc))))
    th = th[:100] if th.shape[0] > 100 else cv2.copyMakeBorder(th, 0, 100 - th.shape[0], 0, 0, cv2.BORDER_CONSTANT)
    panel = np.vstack([cr, th])
    txt = [f"{e['board'][:18]} {e['square']}", f"label {e['label']} -> {e['reader']}", f"p={e['p']:.3f}"]
    out = np.full((panel.shape[0] + 54, panel.shape[1], 3), 255, np.uint8)
    out[:panel.shape[0]] = panel
    for j, t in enumerate(txt):
        cv2.putText(out, t, (3, panel.shape[0] + 15 + 16 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 1, cv2.LINE_AA)
    return out


def pick(group, n):
    """highest-confidence errors first, one per board per round so boards are diverse."""
    group = sorted(group, key=lambda e: -e["p"])
    by_board = {}
    for e in group:
        by_board.setdefault((e["set"], e["board"]), []).append(e)
    out = []
    while len(out) < n and any(by_board.values()):
        for k in list(by_board):
            if by_board[k] and len(out) < n:
                out.append(by_board[k].pop(0))
    return out


def text_slide(lines, path, width=1500, line_h=34):
    img = np.full((line_h * (len(lines) + 2), width, 3), 255, np.uint8)
    for j, t in enumerate(lines):
        cv2.putText(img, t, (20, line_h * (j + 1)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2 if j == 0 else 1, cv2.LINE_AA)
    cv2.imwrite(path, img)


def build(sets, out, calib=None, per_slide=12):
    os.makedirs(os.path.join(out, "captions"), exist_ok=True)
    errs, totals, nboards, nsq = collect(sets, calib)
    add_glare(errs)
    by = {m: [e for e in errs if e["mode"] == m] for m in MODES}
    order = sorted(MODES, key=lambda m: -len(by[m]))
    rows = []
    for m in order:
        g = by[m]
        n = len(g)
        rows.append({"mode": m, "errors": n, "rate": n / max(totals[m], 1), "denominator": totals[m], "boards": len({(e["set"], e["board"]) for e in g}),
                     "confident_p>=0.9": sum(e["p"] >= 0.9 for e in g), "small_board": sum(e["small_board"] for e in g), "far": sum(e["far"] for e in g), "glare": sum(e["glare"] for e in g)})
    lines = [f"Reader failure modes: {len(errs)} errors on {nsq} labelled squares of {nboards} boards ({len(errs) / max(nsq, 1):.4f} per square)",
             f"{'mode':18s} {'errors':>7s} {'rate':>8s} {'of':>7s} {'boards':>7s} {'p>=.9':>6s} {'small':>6s} {'far':>5s} {'glare':>6s}"]
    for r in rows:
        lines.append(f"{r['mode']:18s} {r['errors']:7d} {r['rate']:8.4f} {r['denominator']:7d} {r['boards']:7d} {r['confident_p>=0.9']:6d} {r['small_board']:6d} {r['far']:5d} {r['glare']:6d}")
    lines.append("sets: " + "; ".join(s.split("=")[0] for s in sets))
    text_slide(lines, os.path.join(out, "00_overview.png"))
    open(os.path.join(out, "captions", "00_overview.png.txt"), "w").write("\n".join(lines))
    open(os.path.join(out, "overview.md"), "w").write("```\n" + "\n".join(lines) + "\n```\n")
    cache = {}
    n_slide = 0
    for r in rows:
        if r["errors"] == 0:
            continue
        n_slide += 1
        ex = pick(by[r["mode"]], per_slide)
        cells = []
        for e in ex:
            if e["path"] not in cache:
                cache.clear()
                cache[e["path"]] = cv2.imread(e["path"])
            cells.append(cell(e, cache[e["path"]]))
        cols = 6
        while len(cells) % cols:
            cells.append(np.full_like(cells[0], 255))
        grid = np.vstack([np.hstack(cells[j:j + cols]) for j in range(0, len(cells), cols)])
        title = f"{r['mode']}: {r['errors']} errors, rate {r['rate']:.4f} of {r['denominator']} squares, {r['boards']} boards, {r['confident_p>=0.9']} with p>=0.9 (showing {len(ex)}, most confident first)"
        banner = np.full((40, grid.shape[1], 3), 255, np.uint8)
        cv2.putText(banner, title, (10, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2, cv2.LINE_AA)
        name = f"{n_slide:02d}_{r['mode']}"
        cv2.imwrite(os.path.join(out, name + ".png"), np.vstack([banner, grid]))
        open(os.path.join(out, "captions", name + ".png.txt"), "w").write(title + "\nred outline = the square in the full frame; label = user label, arrow = reader guess, p = calibrated top probability")
    json.dump([{k: v for k, v in e.items() if k not in ("corners",)} for e in errs], open(os.path.join(out, "errors.json"), "w"))
    with open(os.path.join(out, "review_queue.jsonl"), "w") as f:
        for e in sorted(errs, key=lambda e: -e["p"]):
            if e["p"] >= 0.9:
                f.write(json.dumps({"board": e["board"], "sq": e["sq"], "reader": e["reader_id"], "p": round(e["p"], 4)}) + "\n")
    return {"errors": len(errs), "squares": nsq, "boards": nboards, "modes": rows}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", action="append", required=True)
    ap.add_argument("--calib", default=None)
    ap.add_argument("--out", required=True)
    ap.add_argument("--per_slide", type=int, default=12)
    a = ap.parse_args()
    r = build(a.set, a.out, a.calib, a.per_slide)
    print(json.dumps({k: r[k] for k in ("errors", "squares", "boards")}))
    for m in r["modes"]:
        print(m)
