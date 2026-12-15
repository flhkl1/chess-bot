"""Failure gallery of the DEFAULT reader (DINOv2 trunk + 2-means colour head, the runner's head) from a baseline_dump.py dump.

reader2/failure_gallery.py reads eval13 (13-class) dumps; the default reader's dump is a baseline_dump (type logits + side
embedding + occupancy). This script decodes it with baseline_report.decode_all (same decode as the numbers in
docs/yolo_finetune_results.md), converts it to pseudo-logits (decoded class carries the top type probability, rest spread evenly:
`p` in the captions is the reader's top TYPE probability, uncalibrated), and calls failure_gallery.build for the per-mode sheets.
It then adds two views failure_gallery does not have:
  * steep-angle sheets: the errors binned by camera elevation (from the corners, `elev` in the dump meta);
  * board-corner sheet: boards where the detected corners (BoardNet) differ from the labelled ones, with the board's read on both.

  python gallery_default.py --dump OUT/base_B_human45 --items items.json --ids h45_held.json --name human45_heldout --out DIR

Every sheet's title carries model, head, corner source, set and N (the reader that made it must be readable from the picture)."""
import argparse
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]
import baseline_report as br  # noqa: E402
import failure_gallery as fg  # noqa: E402

ELEV_BINS = [(0, 45), (45, 60), (60, 75), (75, 91)]


def to_logits(Z, prefix, pred):
    T = br.softmax(Z[prefix + "type"])
    top = T.max(-1)
    L = np.log(np.full(pred.shape + (13,), 1e-3))
    ar = np.arange(64)
    for i in range(len(pred)):
        rest = (1 - top[i]) / 12
        L[i] = np.log(np.maximum(rest, 1e-6))[:, None] + np.zeros(13)
        L[i, ar, np.maximum(pred[i], 0)] = np.log(np.maximum(top[i], 1e-6))
    return L


def remap(path, pairs):
    for p in pairs:
        old, new = p.split("=", 1)
        if path.startswith(old):
            return new + path[len(old):]
    return path


def header(png, lines):
    """White strip with the reader identity (model, head, corners, set, N) above a sheet; the original title is wrapped under it."""
    im = cv2.imread(png)
    strip = np.full((26 * len(lines) + 10, im.shape[1], 3), 255, np.uint8)
    for j, t in enumerate(lines):
        cv2.putText(strip, t, (10, 22 + 26 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.imwrite(png, np.vstack([strip, im]))


def wrap(t, n=88):
    out, cur = [], ""
    for w in t.split(" "):
        if len(cur) + len(w) + 1 > n:
            out.append(cur)
            cur = w
        else:
            cur = (cur + " " + w).strip()
    return out + [cur]


def prefix_has_det(Z):
    return "det_type" in Z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dump", required=True)
    ap.add_argument("--items", required=True)
    ap.add_argument("--ids", default=None, help="json list of items (e.g. h45_held.json): keep only these ids")
    ap.add_argument("--name", required=True)
    ap.add_argument("--model", default="DINOv2-B trunk, 2-means colour head (default reader)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--remap", action="append", default=[], help="OLD=NEW path prefix replacement for item images")
    ap.add_argument("--per_slide", type=int, default=12)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    Z = dict(np.load(a.dump + ".npz"))
    meta = json.load(open(a.dump + ".meta.json"))
    items = {x["id"]: x for x in json.load(open(a.items))}
    keep = None if a.ids is None else {x["id"] for x in json.load(open(a.ids))}
    sel = np.array([(keep is None or m["id"] in keep) and m["id"] in items and os.path.exists(remap(items[m["id"]]["path"], a.remap)) for m in meta])
    print("boards selected", int(sel.sum()), "of", len(meta))
    Z["_y"] = np.array([m["y"] for m in meta])
    summary = {"name": a.name, "model": a.model}
    for corner_src, prefix in (("labelled corners", ""), ("detected corners (BoardNet)", "det_")):
        if prefix + "type" not in Z:
            continue
        pred = br.decode_all(Z, prefix, "lum")
        ok_board = np.array([(m.get("det_ok", True) if prefix else True) for m in meta]) & (pred[:, 0] >= 0)
        use = sel & ok_board
        Y = Z["_y"]
        valid = (Y >= 0)
        sqs = float(((pred == Y) & valid)[use].sum() / max(valid[use].sum(), 1))
        ex = int(((pred == Y) | ~valid).all(1)[use].sum())
        summary[corner_src] = {"boards": int(use.sum()), "excluded_det_failed": int((sel & ~ok_board).sum()), "squares_right": sqs, "exact_boards": ex}
        tag = "gt" if not prefix else "det"
        base = os.path.join(a.out, f"{a.name}_{tag}_dump")
        Lg = to_logits(Z, prefix, pred)
        m2 = [m for m, u in zip(meta, use) if u]
        json.dump(m2, open(base + ".meta.json", "w"))
        np.savez(base + ".npz", logits=Lg[use])
        sub = os.path.join(a.out, tag)
        its = []
        for m in m2:
            it = dict(items[m["id"]])
            it["path"] = remap(it["path"], a.remap)
            its.append(it)
        ip = base + "_items.json"
        json.dump(its, open(ip, "w"))
        res = fg.build([f"{a.name}={base}:{ip}"], sub, None, a.per_slide)
        summary[corner_src]["failure_modes"] = res["modes"]
        # steep-angle sheets
        errs, totals, nb, nsq = fg.collect([f"{a.name}={base}:{ip}"], None)
        elev = {m["id"]: m["elev"] for m in m2}
        occ = {}
        for e in errs:
            e["elev"] = elev[e["board_id"]]
        for it, m in zip(its, m2):
            y = np.array(it["y"])
            b = [i for i, (lo, hi) in enumerate(ELEV_BINS) if lo <= m["elev"] < hi][0]
            occ[b] = occ.get(b, 0) + int((y > 0).sum())
        cache = {}
        bins = []
        for b, (lo, hi) in enumerate(ELEV_BINS):
            g = [e for e in errs if lo <= e["elev"] < hi]
            nbd = len({e["board_id"] for e in g})
            bins.append({"bin": f"{lo}-{hi} deg", "errors": len(g), "occupied_squares": occ.get(b, 0), "boards_with_errors": nbd,
                         "boards_in_bin": sum(lo <= m["elev"] < hi for m in m2), "type_errors": sum(e["mode"] not in ("piece_read_empty", "empty_read_piece", "side_flip") for e in g)})
            if not g:
                continue
            ex_ = fg.pick(g, a.per_slide)
            cells = []
            for e in ex_:
                if e["path"] not in cache:
                    cache.clear()
                    cache[e["path"]] = cv2.imread(e["path"])
                cells.append(fg.cell(e, cache[e["path"]]))
            while len(cells) % 6:
                cells.append(np.full_like(cells[0], 255))
            grid = np.vstack([np.hstack(cells[j:j + 6]) for j in range(0, len(cells), 6)])
            title = (f"STEEP ANGLE {lo}-{hi} deg | {a.model} | {corner_src} | {a.name}: {len(g)} errors on {occ.get(b, 0)} occupied squares, "
                     f"{bins[-1]['boards_in_bin']} boards (showing {len(ex_)})")
            banner = np.full((40, grid.shape[1], 3), 255, np.uint8)
            cv2.putText(banner, title, (10, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
            name = f"elev_{b}_{lo}_{hi}"
            cv2.imwrite(os.path.join(sub, name + ".png"), np.vstack([banner, grid]))
            open(os.path.join(sub, "captions", name + ".png.txt"), "w").write(title + "\nred outline = square; label -> reader; p = uncalibrated top type probability")
        summary[corner_src]["elevation_bins"] = bins
        ident = f"READER: {a.model} | CORNERS: {corner_src} | SET: {a.name}, {int(use.sum())} boards, {int(valid[use].sum())} labelled squares"
        for f in sorted(os.listdir(sub)):
            if f.endswith(".png") and f.startswith(("0", "elev_")) and f != "00_overview.png" or f == "00_overview.png":
                cap = open(os.path.join(sub, "captions", f + ".txt")).read().split("\n")[0]
                header(os.path.join(sub, f), wrap(ident) + wrap(cap))
    # board-corner sheet: detected vs labelled corners, per board
    rows = []
    for m in meta:
        if m["id"] in (keep if keep is not None else {m["id"]}):
            rows.append({"id": m["id"], "det_ok": m.get("det_ok"), "det_err_sq": m.get("det_err_sq"), "det_nmatch": m.get("det_nmatch"), "det_score": m.get("det_score")})
    summary["corner_rows"] = rows
    # BOARD-CORNER sheet: worst detected-corner boards first (the dump keeps only the error, not the detected corners, so the
    # outline drawn is the LABELLED board and the caption carries the detector's error in squares).
    if prefix_has_det(Z):
        bad = sorted([r for r in rows if r["det_ok"] is not None], key=lambda r: (r["det_ok"], -(r["det_err_sq"] or 0)))[:12]
        cells = []
        for r in bad:
            it = items[r["id"]]
            im = cv2.imread(remap(it["path"], a.remap))
            c = np.asarray(it["corners"], np.int32)
            cv2.polylines(im, [c], True, (0, 0, 255), max(2, im.shape[1] // 250))
            th = cv2.resize(im, (300, int(300 * im.shape[0] / im.shape[1])))[:220]
            th = cv2.copyMakeBorder(th, 0, 220 - th.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(255, 255, 255))
            tx = [r["id"].split("/")[-1][:30], "detector FAILED (no board found)" if not r["det_ok"] else f"corner error {r['det_err_sq']:.2f} squares",
                  f"matched {r['det_nmatch']}, score {r['det_score']:.2f}" if r["det_ok"] else ""]
            cell_ = np.full((th.shape[0] + 60, 300, 3), 255, np.uint8)
            cell_[:th.shape[0]] = th
            for j, t in enumerate(tx):
                cv2.putText(cell_, t, (3, th.shape[0] + 16 + 16 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 1, cv2.LINE_AA)
            cells.append(cell_)
        while len(cells) % 4:
            cells.append(np.full_like(cells[0], 255))
        grid = np.vstack([np.hstack(cells[j:j + 4]) for j in range(0, len(cells), 4)])
        nfail = sum(1 for r in rows if r["det_ok"] is False)
        nbad = sum(1 for r in rows if r["det_ok"] and r["det_err_sq"] > 0.5)
        cap = f"BOARD CORNERS: BoardNet-detected corners, {len(rows)} boards: {nfail} not found, {nbad} found but off by more than 0.5 squares; worst 12 shown, red = labelled board"
        ident = f"READER: {a.model} | CORNERS: BoardNet (shipped finder) vs labelled | SET: {a.name}"
        os.makedirs(os.path.join(a.out, "corners", "captions"), exist_ok=True)
        pth = os.path.join(a.out, "corners", "corners_worst.png")
        cv2.imwrite(pth, grid)
        header(pth, wrap(ident) + wrap(cap))
        open(os.path.join(a.out, "corners", "captions", "corners_worst.png.txt"), "w").write(cap)
        summary["corner_summary"] = {"boards": len(rows), "not_found": nfail, "off_more_than_0.5_sq": nbad}
    json.dump(summary, open(os.path.join(a.out, "summary.json"), "w"), indent=1, default=float)
    print(json.dumps({k: v for k, v in summary.items() if k not in ("corner_rows",)}, indent=1, default=float)[:4000])


if __name__ == "__main__":
    main()
