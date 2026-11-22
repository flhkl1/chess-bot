# ruff: noqa: SIM115
"""feh deck of EXAMPLE PHOTOS: YOLO's board read drawn on the test images, every square marked right (green letter) or wrong (red square, "said/true").
  python examples.py --tag s [--variant a|b|br] [--per-set 12] [--sets ...] [--thr 0.25]     (cwd = data checkout, like score_sets.py)
Decodes WORK/preds/<tag>/<set>.pkl (infer.py) exactly like score_sets.py (same corners, rotation rule and threshold; the threshold is read from OUT/scores_<tag>*.json).
Variants: a = YOLO-detect on the SAME corners the ViT-S used; b = fully YOLO on the raw pose corners (deck: b-raw); br = b + lattice refinement (deck: b, the headline fully YOLO).
Per set: a random third of the fully right boards, a third with 1-3 wrong squares, a third with 4+ wrong or no board (short groups topped up from the others), so mistakes are over-shown;
the true shares are on the overview. Photos are chosen from OUT/rows_<tag>/<set>.json when present (fast) and re-decoded for drawing (a mismatch is printed).
Output: OUT/feh_examples_<variant>/NN_name.png + captions/NN_name.txt (gitignored: shows YouTube frames). Slide 00 is the overview.
Open: cd results/pieces/yolo/feh_examples_a && feh --auto-zoom --draw-filename --sort name --info 'cat captions/$(basename %f .png).txt' *.png"""
import argparse
import glob
import json
import os
import pickle
import sys

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_sets as SS  # noqa: E402
import ycommon as Y  # noqa: E402

GROUPS = {  # group -> (preds pickle of infer.py, title)
    "video_test": ("video_test", "held-out videos, validated corners (1,906)"),
    "video_all_yunker": ("video_all_yunker", "Yunker test, all fetched frames"),
    "video_all_chessflow": ("video_all_chessflow", "ChessFlow test, all fetched frames"),
    "chessred_test": ("chessred_test", "ChessReD test (306)"),
    "fenit": ("fenit", "Fenit (299, unseen wooden sets)"),
    "chessq_ver30": ("chessq", "ChessQ, eye-verified corners (30)"),
    "chessq_auto50": ("chessq", "ChessQ fully automatic (50)"),
}
VARIANTS = {"a": "YOLO-detect on the same corners as the ViT-S (a)", "b": "fully YOLO, raw pose corners (b-raw)", "br": "fully YOLO, pose + lattice refinement (b)"}
ROWKEY = {"a": "pred", "b": "pred_b", "br": "pred_br"}  # score_sets.py row field of each variant
GREEN, ORANGE, RED, A1 = (60, 200, 60), (0, 165, 255), (40, 40, 230), (0, 255, 255)  # BGR
TILE = 640
BUCKETS = ["all 64 right", "1-3 wrong", "4+ wrong or no board"]


def load_items(group):
    if group == "video_test":
        return Y.load_video_items("items_test")
    if group == "chessred_test":
        return Y.load_chessred("test")
    if group == "fenit":
        return Y.load_fenit()
    if group.startswith("video_all_"):
        return Y.load_video_all(group.split("_")[-1])
    items = Y.load_chessq()
    return [it for it in items if it["corners_ver"] is not None] if group == "chessq_ver30" else items


def read(group, it, p, variant, thr):
    """(pred (64,), corners a1,h1,h8,a8 the prediction is laid out on, or None = no board), decoded exactly as score_sets.py scores this set and variant"""
    if variant == "a":
        c = it.get({"chessq_ver30": "corners_ver", "chessq_auto50": "corners_auto"}.get(group, "corners"))
        if group.startswith("video_all_"):
            c = None if it["vit"] is None else np.asarray(it["vit"]["rolled"], float)
        f = it.get("f")
    else:
        c, f = SS.pose_corners(p), None
        if c is not None and variant == "br":
            c = SS.refined(it["path"], c)[0]
    if c is None:
        return np.zeros(64, int), None
    if group.startswith("video_all_"):  # FEN labels (a1 unknown): best of the 4 rotations by occupancy, as in score_sets.py
        pred, k = SS.best_rot(c, p, f, thr, it["y"])
        return pred, np.roll(c, -k, axis=0)
    return SS.decode_with(c, p, f, thr), np.asarray(c, float)


def bucket(wrong):
    return min(2, int(wrong > 0) + int(wrong > 3))


def pick(wrong, n, rng):
    """indices: n // 3 at random from each bucket (short buckets topped up from the others), ordered by bucket"""
    B = [list(rng.permutation([i for i, w in enumerate(wrong) if bucket(w) == b])) for b in range(3)]
    take = [min(n // 3 + (b < n % 3), len(B[b])) for b in range(3)]
    for b in range(3):
        take[b] += min(n - sum(take), len(B[b]) - take[b])
    return [i for b in range(3) for i in B[b][: take[b]]]


def label(c):
    return "-" if c == 0 else Y.NAMES[c]


def txt(im, s, xy, col, fs=0.45, th=1, center=False):
    (w, h), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, fs, th)
    x, y = (int(xy[0] - w / 2), int(xy[1] + h / 2)) if center else (int(xy[0]), int(xy[1]))
    cv2.putText(im, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, fs, (0, 0, 0), th + 2, cv2.LINE_AA)
    cv2.putText(im, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, fs, col, th, cv2.LINE_AA)


def draw(it, pred, corners, vit_wrong, elev):
    """one tile: the photo (longest side TILE px), board grid, green letter on every right piece, red square + "said/true" on every wrong square, a1 dot, frame coloured by bucket, footer"""
    im = cv2.imread(it["path"])
    H, W = im.shape[:2]
    s = TILE / max(W, H)
    im = cv2.resize(im, (round(W * s), round(H * s)), interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_CUBIC)
    y = np.asarray(it["y"])
    wrong = int((pred != y).sum())
    if corners is None:
        txt(im, "no board found", (im.shape[1] / 2, im.shape[0] / 2), RED, 0.9, 2, center=True)
    else:
        Hm = cv2.getPerspectiveTransform(Y.OUTER, (np.asarray(corners, float) * s).astype(np.float32))

        def pt(q):
            return cv2.perspectiveTransform(np.asarray(q, np.float32).reshape(-1, 1, 2), Hm).reshape(-1, 2)

        quad = pt([[q % 8 + dx, q // 8 + dy] for q in range(64) for dx, dy in ((0, 0), (1, 0), (1, 1), (0, 1))]).reshape(64, 4, 2)
        over = im.copy()
        for q in np.flatnonzero(pred != y):
            cv2.fillPoly(over, [quad[q].round().astype(np.int32)], RED)
        im = cv2.addWeighted(over, 0.4, im, 0.6, 0)
        for i in range(9):
            for a, b in (([i, 0], [i, 8]), ([0, i], [8, i])):
                p0, p1 = pt([a, b]).round().astype(int)
                cv2.line(im, tuple(map(int, p0)), tuple(map(int, p1)), (230, 230, 230), 1, cv2.LINE_AA)
        for q in np.flatnonzero((pred != y) | (y > 0)):
            s_ = f"{label(pred[q])}/{label(y[q])}" if pred[q] != y[q] else label(y[q])
            fs = float(np.clip(0.8 * np.ptp(quad[q, :, 0]) / cv2.getTextSize(s_, cv2.FONT_HERSHEY_SIMPLEX, 1, 1)[0][0], 0.25, 0.6))  # fit the square's width in the image
            txt(im, s_, quad[q].mean(0), RED if pred[q] != y[q] else GREEN, fs, center=True)
        cv2.circle(im, tuple(map(int, pt([[0, 0]])[0].round())), 5, A1, -1, cv2.LINE_AA)
    im = cv2.copyMakeBorder(im, 0, 42, 0, 0, cv2.BORDER_CONSTANT, value=(0, 0, 0))
    txt(im, it["id"][:60] + (f"   elev {elev:.0f} deg" if elev is not None else ""), (5, im.shape[0] - 25), (255, 255, 255), 0.42)
    verdict = "YOLO: all 64 right" if wrong == 0 else f"YOLO: {wrong} wrong" + (" (no board)" if corners is None else "")
    txt(im, verdict + (f"   |   ViT-S: {vit_wrong} wrong" if vit_wrong is not None else ""), (5, im.shape[0] - 7), (255, 255, 255), 0.42)
    return cv2.copyMakeBorder(im, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=(GREEN, ORANGE, RED)[bucket(wrong)])


def sheet(tiles, title, path):
    """up to 3 x 2 tiles under a title band"""
    w = TILE + 8
    rows = []
    for k in range(0, len(tiles), 3):
        ts = tiles[k : k + 3]
        h = max(t.shape[0] for t in ts)
        ts = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, w - t.shape[1], cv2.BORDER_CONSTANT) for t in ts]
        rows.append(np.hstack(ts + [np.zeros((h, w, 3), np.uint8)] * (3 - len(ts))))
    im = np.vstack([np.zeros((46, 3 * w, 3), np.uint8)] + rows)
    txt(im, title, (12, 31), (255, 255, 255), 0.8, 2)
    cv2.imwrite(path, im)


def text_slide(path, title, lines):
    fig = plt.figure(figsize=(13, 7.5))
    fig.text(0.04, 0.94, title, fontsize=20, weight="bold", va="top")
    fig.text(0.04, 0.86, "\n".join(lines), fontsize=min(12.5, 880 / (0.6 * max(len(x) for x in lines))), va="top", family="monospace")
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)


def main(a):
    thr = a.thr
    if thr is None:
        sc = sorted(glob.glob(f"{Y.OUT}/scores_{a.tag}.json") + glob.glob(f"{Y.OUT}/scores_{a.tag}__*.json"))
        if not sc:
            sys.exit(f"no {Y.OUT}/scores_{a.tag}*.json: run score_sets.py first or pass --thr")
        thr = json.load(open(sc[0]))["thr"]
    out = f"{Y.OUT}/feh_examples_{a.variant}"
    os.makedirs(f"{out}/captions", exist_ok=True)
    for f in glob.glob(f"{out}/*.png") + glob.glob(f"{out}/captions/*.txt"):
        os.remove(f)
    rng = np.random.default_rng(a.seed)
    table, n_slide = [], 1
    for group in a.sets.split(","):
        pk = f"{Y.WORK}/preds/{a.tag}/{GROUPS[group][0]}.pkl"
        if not os.path.exists(pk):
            print("skip", group, "(no", pk + ")")
            continue
        preds, items = pickle.load(open(pk, "rb")), load_items(group)
        rf = f"{Y.OUT}/rows_{a.tag}/{group}.json"
        rows = {r["id"]: r for r in json.load(open(rf))} if os.path.exists(rf) else {}
        wrong = []
        for it in items:
            r = rows.get(it["id"], {})
            pred = np.asarray(r[ROWKEY[a.variant]]) if ROWKEY[a.variant] in r else read(group, it, preds[it["id"]], a.variant, thr)[0]
            wrong.append(int((pred != np.asarray(it["y"])).sum()))
        share = [100 * np.mean([bucket(w) == b for w in wrong]) for b in range(3)]
        sel = pick(wrong, a.per_set, rng)
        tiles, differ = [], 0
        for i in sel:
            it, p = items[i], preds[items[i]["id"]]
            pred, c = read(group, it, p, a.variant, thr)
            r = rows.get(it["id"], {})
            differ += ROWKEY[a.variant] in r and list(map(int, pred)) != list(r[ROWKEY[a.variant]])
            vit_wrong = int((np.asarray(r["vit"]) != np.asarray(it["y"])).sum()) if "vit" in r else None
            elev = Y.view_angles(c, p["W"], p["H"], it.get("f") if a.variant == "a" else None)[0] if c is not None else None
            tiles.append(draw(it, pred, c, vit_wrong, elev))
        if differ:
            print(f"WARNING {group}: {differ} of {len(sel)} shown photos decode differently from {rf}")
        title = GROUPS[group][1]
        table.append(f"  {title[:42]:42s} {len(items):6d}   {share[0]:5.1f}%   {share[1]:5.1f}%   {share[2]:5.1f}%   {len(sel):3d}")
        for k in range(0, len(tiles), 6):
            stem = f"{n_slide:02d}_{group}_{k // 6 + 1}"
            sheet(tiles[k : k + 6], f"{title}: {VARIANTS[a.variant]}   ({k // 6 + 1}/{(len(tiles) + 5) // 6})", f"{out}/{stem}.png")
            ids = ", ".join(items[i]["id"] for i in sel[k : k + 6])
            open(f"{out}/captions/{stem}.txt", "w").write(
                f"{title}, {VARIANTS[a.variant]}, threshold {thr}. In the whole set: {share[0]:.1f}% of photos all 64 right, {share[1]:.1f}% 1-3 wrong, {share[2]:.1f}% 4+ wrong or no board; "
                f"these sheets show about a third of each. Green letter = right piece; red square 'said/true' = wrong ('-' = empty, upper case White); yellow dot = a1. Photos: {ids}.\n")
            n_slide += 1
        print(group, len(items), "photos, shares", [round(float(x), 1) for x in share], "->", len(sel), "shown", flush=True)
    ov = [f"{VARIANTS[a.variant]}, tag {a.tag}, confidence threshold {thr}. Each tile is one test photo.",
          "", "Green letter = piece read right.  Red square 'said/true' = wrong square: YOLO said / the truth ('-' = empty;",
          "upper case White, lower case Black).  Yellow dot = a1.  Footer: YOLO's wrong squares and the ViT-S's on the same photo.",
          "Frame: green = all 64 right, orange = 1-3 wrong, red = 4+ wrong or no board found.", "",
          "Each set shows about a third of each group at random, so mistakes are over-shown. The true shares of all photos:", "",
          f"  {'set':42s} {'photos':>6s}   {'all ok':>6s}   {'1-3':>6s}   {'4+':>6s}   shown"] + table + [
          "", "'All fetched' video frames have FEN labels with a1 unknown: the best of the 4 board rotations is used, as in the scores.",
          f"Regenerate: python src/pieces/yolo/examples.py --tag {a.tag} --variant {a.variant} --per-set {a.per_set} --seed {a.seed}"]
    text_slide(f"{out}/00_overview.png", "YOLO11 example photos: right and wrong squares", ov)
    open(f"{out}/captions/00_overview.txt", "w").write(f"Overview: legend and the true share of fully right / 1-3 wrong / 4+ wrong photos in each test set ({VARIANTS[a.variant]}).\n")
    print("deck:", out, n_slide, "slides")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--variant", default="a", choices=list(VARIANTS))
    ap.add_argument("--sets", default=",".join(GROUPS))
    ap.add_argument("--per-set", type=int, default=12, help="photos per set, 6 per slide")
    ap.add_argument("--thr", type=float, default=None, help="default: the threshold stored in OUT/scores_<tag>*.json")
    ap.add_argument("--seed", type=int, default=0)
    main(ap.parse_args())
