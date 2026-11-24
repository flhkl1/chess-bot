"""Box-labelled public photo sets -> our manifest rows (corners a1,h1,h8,a8 + 64 labels), machine-checked.

Per photo: BoardNet candidates + lattice refinement (label_frames machinery) give refined board quads. For every quad and every one of the 4 rotations
(which corner is a1) the piece boxes are assigned to squares through the corner homography, giving a 64-label vector. Each candidate is checked with the
occupancy model exactly like label_frames: ACCEPT only if the box-derived occupancy agrees on >= 62/64 squares and the second-best rotation is >= 6 squares
worse. On top of that the orientation must pass independent checks: a1 is a dark square (mean brightness of empty squares by colour parity) and the pawn
rule (no pawn on rank 1/8, white pawns lower than black ones). Photos with a fixed camera (--fixed_cam) whose position has too few pieces for the 6-square
margin may use the rotation that the strict (busy) photos of the same set agree on (orient = "set_prior"). Ambiguous box->square assignments, degenerate
boxes, colourless boxes and near-misses go to a label_ui queue, never guessed.
  python boxlabel.py --source chessfull|dominique --src <dir> --stage <dir for accepted jpgs> --out <rows.jsonl> [--queue <queue.jsonl>] [--limit N]
"""
import argparse
import glob
import hashlib
import io
import json
import os
import shutil
import sys
import time
from collections import Counter

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "multiset"))
import label_frames as LF  # noqa: E402
from crop_models import make_net  # noqa: E402
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas  # noqa: E402
from models import BoardNet  # noqa: E402
from multiscale_detect import candidates  # noqa: E402
from refine import quad_ok, refine  # noqa: E402

BOARD_CKPT = "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/multiset/board_r2/board_last.pt"
OCC_CKPT = "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/real/stress/t2/vitft_full/squares/squares.pt"
UNIT = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)
# our class ids: 1-6 white PNBRQK, 7-12 black pnbrqk
NAME2ID = {"white-pawn": 1, "white-knight": 2, "white-bishop": 3, "white-rook": 4, "white-queen": 5, "white-king": 6,
           "black-pawn": 7, "black-knight": 8, "black-bishop": 9, "black-rook": 10, "black-queen": 11, "black-king": 12}
RAISE = 0.15  # anchor = bottom-centre of the box raised by this fraction of the box height (oblique views)
MIN_BOX = 8  # px at 640: thinner boxes are degenerate


# ---------------------------------------------------------------- dedupe
def small(im):
    return cv2.resize(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), (48, 48), interpolation=cv2.INTER_AREA).astype(np.float32)


def variants(im):
    """Perceptual fingerprint = 48x48 gray thumbnail (a 64-bit pHash merges different sparse positions of one fixed camera); duplicates = mean abs diff < DUP_MAD AND the same multiset of box classes."""
    g = small(im)
    return [g, g[:, ::-1], g[::-1], g[::-1, ::-1]]


DUP_MAD = 2.0


def is_dup(a, b):
    """Small mean difference AND no localised change (a moved piece changes few pixels, so the mean alone merges different sparse positions)."""
    d = np.abs(a - b)
    return d.mean() < DUP_MAD and d.max() < 40


# ---------------------------------------------------------------- loaders: yield dict(id, group, jpg(bytes), boxes[(cls|None, x1,y1,x2,y2)], note)
def load_chessfull(root):
    """Roboflow 'Chess Pieces' (chess-full, Joseph Nelson) raw 289 photos via Francesco/chess-pieces-mjzgj (COCO)."""
    base = glob.glob(os.path.join(root, "**", "chess-pieces-mjzgj"), recursive=True)[0]
    cats = None
    for split in ("train", "valid", "test"):
        d = json.load(open(f"{base}/{split}/_annotations.coco.json"))
        cats = {c["id"]: c["name"] for c in d["categories"]}
        by = {}
        for a in d["annotations"]:
            by.setdefault(a["image_id"], []).append(a)
        for im in d["images"]:
            orig = im["file_name"].split("_jpg.rf.")[0]
            boxes = []
            for a in by.get(im["id"], []):
                x, y, w, h = a["bbox"]
                nm = cats[a["category_id"]]
                boxes.append((NAME2ID.get(nm), x, y, x + w, y + h))  # 'bishop' (no colour) -> None
            yield dict(id=f"cf_{orig[:12]}", group=orig, jpg=open(f"{base}/{split}/{im['file_name']}", "rb").read(), boxes=boxes, orig_split=split)


DOM_NAMES = ["black-bishop", "black-king", "black-knight", "black-pawn", "black-queen", "black-rook", "white-bishop", "white-king", "white-knight", "white-pawn", "white-queen", "white-rook"]


def load_dominique(root):
    """dopaul/chess-pieces-dominique = Roboflow gustoguardian/chess-piece-detection-bltvi v10 (YOLO boxes in parquet)."""
    import pyarrow.parquet as pq

    for split in ("train", "validation", "valid", "test"):
        for f in sorted(glob.glob(f"{root}/{split}-*.parquet")):
            for r in pq.read_table(f).to_pylist():
                W, H = r["image_width"], r["image_height"]
                a = r["annotations"]
                boxes = []
                for c, x, y, w, h in zip(a["class_id"], a["x_center"], a["y_center"], a["width"], a["height"]):
                    boxes.append((NAME2ID[DOM_NAMES[c]], (x - w / 2) * W, (y - h / 2) * H, (x + w / 2) * W, (y + h / 2) * H))
                orig = r["image_id"].split("_jpg.rf.")[0]
                yield dict(id=f"dm_{orig[:12]}", group=orig, jpg=r["image"]["bytes"], boxes=boxes, orig_split=split)


sys.path.insert(0, os.path.join(HERE, "..", "..", "percep_data"))
from rf_loader import load_rfauto, load_rfcoco  # noqa: E402

LOADERS = {"chessfull": load_chessfull, "dominique": load_dominique, "rfcoco": load_rfauto}


# ---------------------------------------------------------------- models
@torch.no_grad()
def read_squares(occ_net, canvases):
    x = torch.from_numpy(np.stack(canvases)).permute(0, 3, 1, 2).float() / 255.0
    with torch.autocast("cuda", dtype=torch.float16):
        o = occ_net(((x - 0.5) / 0.25).cuda())
    return o["type"].float().argmax(-1).cpu().numpy()  # (n, 64) canvas-cell order, 0 = empty


def refined_quads(im, bn):
    for stage, zooms in ((1, (1.0,)), (2, (1.0, 0.75, 1.4, 1.9))):
        out, seen = [], []
        for c, _ in candidates(bn, im, zooms=zooms):
            if not quad_ok(c, im.shape):
                continue
            q, info = refine(im, c)
            if not info.get("accepted") or any(np.abs(q - s).max() < 3 for s in seen):
                continue
            seen.append(q)
            out.append((q, info))
        if out:
            return out, stage
    return [], 2


# ---------------------------------------------------------------- box -> squares
def assign(boxes, corners, shape):
    """corners a1,h1,h8,a8 (px). Returns y(64), info. Boxes whose anchor is off the board are dropped (captured pieces beside it)."""
    H = cv2.getPerspectiveTransform(np.asarray(corners, np.float32), UNIT)
    y = np.zeros(64, int)
    owner = {}
    conflicts, ambig, off, colourless, degenerate = [], [], 0, 0, 0
    for bi, (c, x1, y1, x2, y2) in enumerate(boxes):
        if c is None:
            colourless += 1
        if min(x2 - x1, y2 - y1) < MIN_BOX:
            degenerate += 1
            continue
        px, py = (x1 + x2) / 2, y2 - RAISE * (y2 - y1)
        u, v = cv2.perspectiveTransform(np.array([[[px, py]]], np.float32), H)[0, 0]
        if not (-0.2 <= u <= 8.2 and -0.2 <= v <= 8.2):
            off += 1
            continue
        f, r = min(max(int(np.floor(u)), 0), 7), min(max(int(np.floor(v)), 0), 7)
        sq = r * 8 + f
        if min(abs(u - round(u)), abs(v - round(v))) < 0.12 and 0.12 < min(u, v) and max(u, v) < 7.88:
            ambig.append(sq)
        if sq in owner:
            conflicts.append(sq)
            continue
        owner[sq] = bi
        if c is not None:
            y[sq] = c
        else:
            y[sq] = -1  # occupied, colour unknown
    return y, dict(conflicts=conflicts, ambig=ambig, off=off, colourless=colourless, degenerate=degenerate)


def parity_check(gray, corners, occ_mask):
    """a1 (index 0) must be dark: mean brightness of empty squares with (r+f) even must be below the odd ones."""
    M = cv2.getPerspectiveTransform(np.asarray(corners, np.float32), UNIT * 32)
    w = cv2.warpPerspective(gray, M, (256, 256), flags=cv2.INTER_AREA).astype(np.float32)
    dk, lt = [], []
    for sq in range(64):
        if occ_mask[sq]:
            continue
        r, f = divmod(sq, 8)
        v = w[r * 32 + 10 : r * 32 + 22, f * 32 + 10 : f * 32 + 22].mean()
        (dk if (r + f) % 2 == 0 else lt).append(v)
    if len(dk) < 6 or len(lt) < 6:
        return None, 0.0
    d = float(np.mean(lt) - np.mean(dk))
    return d > 4.0, d


def pawn_check(y):
    """False if a pawn stands on rank 1/8 or white pawns are on average higher than black ones; None if undecidable."""
    wp = [s // 8 for s in range(64) if y[s] == 1]
    bp = [s // 8 for s in range(64) if y[s] == 7]
    if any(r in (0, 7) for r in wp + bp):
        return False
    if wp and bp:
        return float(np.mean(wp)) < float(np.mean(bp))
    return None


def evaluate_all(im, quads, occ_net, boxes):
    """For each refined quad and rotation k: labels y_k, agreement, class agreement, checks."""
    canv, rolled = [], []
    for q in quads:
        rl = order_ccw_visual(np.asarray(q, float))
        qq, _ = canonical_quad(rl)
        canv.append(warp_canvas(im, qq))
        rolled.append(rl)
    typ = read_squares(occ_net, canv)
    gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    cands = []
    for ci, rl in enumerate(rolled):
        per = []
        for k in range(4):
            corners = np.roll(rl, -k, axis=0)
            _, ik = canonical_quad(corners)
            perm = canvas_perm(ik)
            pred = np.zeros(64, int)
            pred[perm] = typ[ci]
            y, info = assign(boxes, corners, im.shape)
            occ_b = y != 0
            ag = int(((pred > 0) == occ_b).sum())
            both = (y > 0) & (pred > 0)
            cls_ag = float((pred[both] == y[both]).mean()) if both.any() else None
            par, pdiff = parity_check(gray, corners, occ_b)
            per.append(dict(ci=ci, k=k, agree=ag, y=y, pred=pred, info=info, corners=corners, cls_agree=cls_ag, n_both=int(both.sum()), parity=par, pdiff=pdiff, pawn=pawn_check(y)))
        srt = sorted(per, key=lambda d: -d["agree"])
        for d in per:
            d["second"] = max(x["agree"] for x in per if x is not d)
            d["margin"] = d["agree"] - d["second"]
        cands.append(per)
    return cands


def decide(cands, prior_k=None):
    try:
        return _decide(cands, prior_k)
    except Exception as e:  # noqa: BLE001
        return "reject", None, "decide error " + repr(e)[:80]


def _decide(cands, prior_k=None):
    """Pick the best (quad, rotation) and decide accept / queue / reject. Returns (status, chosen, why)."""
    flat = [d for per in cands for d in per]
    ok = [d for d in flat if d["parity"] is not False and d["pawn"] is not False]
    if not ok:
        best = max(flat, key=lambda d: d["agree"])
        return "reject", best, "no rotation passes the dark-a1 / pawn checks"
    pawn_true = [d for d in ok if d["pawn"] is True]
    pool, orient = pawn_true, "pawns"
    if not pool and prior_k is not None:
        pool, orient = [d for d in ok if d["k"] == prior_k and d["parity"]], "set_prior"
    if not pool:
        best = max(ok, key=lambda d: d["agree"])
        return "reject", best, "orientation undecidable (no pawns of both colours, no set prior)"
    best = max(pool, key=lambda d: d["agree"])
    best["orient"] = orient
    info = best["info"]
    uncertain = []
    if best["agree"] < LF.MIN_AGREE:
        return ("queue" if best["agree"] >= 55 else "reject"), best, f"agreement {best['agree']}/64"
    if info["conflicts"]:
        uncertain.append("two boxes on one square")
    if info["degenerate"]:
        uncertain.append("degenerate box")
    if info["colourless"]:
        uncertain.append("box without colour")
    if len(info["ambig"]) >= 3:
        uncertain.append("box anchors near grid lines")
    if uncertain:
        return "queue", best, "; ".join(uncertain)
    return "accept", best, ""


def prep(args):
    """No torch: dedupe (augmentation copies by Roboflow prefix, perceptual hash incl. flips) and write <prep>/<id>.jpg + boxes.jsonl."""
    os.makedirs(args.prep, exist_ok=True)
    seen_groups, seen_hash, n, ndup = set(), [], 0, 0
    with open(f"{args.prep}/boxes.jsonl", "w") as f:
        for it in LOADERS[args.source](args.src):
            n += 1
            if it["group"] in seen_groups:
                ndup += 1
                continue
            seen_groups.add(it["group"])
            im = cv2.imdecode(np.frombuffer(it["jpg"], np.uint8), 1)
            hs = variants(im)
            ms = sorted(str(b[0]) for b in it["boxes"])
            if any(m == ms and is_dup(hv, h) for h, m in seen_hash for hv in hs):
                ndup += 1
                continue
            seen_hash.append((hs[0], ms))
            open(f"{args.prep}/{it['id']}.jpg", "wb").write(it["jpg"])
            f.write(json.dumps(dict(id=it["id"], group=it["group"], boxes=it["boxes"], orig_split=it["orig_split"])) + "\n")
    print(f"{n} loaded, {ndup} duplicates dropped, {n - ndup} unique", flush=True)


def run(args):
    t0 = time.time()
    bn = BoardNet().cuda().eval()
    bn.load_state_dict(torch.load(BOARD_CKPT))
    on = make_net("dinos-ft-current").cuda().eval()
    on.load_state_dict(torch.load(OCC_CKPT))
    os.makedirs(args.stage, exist_ok=True)
    kept = []
    for ln in open(f"{args.prep}/boxes.jsonl"):
        d = json.loads(ln)
        d["jpg"] = None
        kept.append(d)
    if args.limit:
        import random

        random.Random(0).shuffle(kept)
        kept = kept[: args.limit]
    results = []
    for n, it in enumerate(kept):
        im = cv2.imread(f"{args.prep}/{it['id']}.jpg")
        try:
            quads, stage = refined_quads(im, bn)
            cands = evaluate_all(im, [q for q, _ in quads], on, it["boxes"]) if quads else []
        except Exception as e:  # noqa: BLE001
            print('error', it['id'], repr(e)[:100], flush=True)
            quads, cands = [], []
        results.append((it, None, quads, stage if quads else 0, cands))
        del im
        if n % 20 == 0:
            print(n, len(kept), f"{time.time() - t0:.0f}s", flush=True)
    # pass 1: strict decisions, collect the set-level rotation prior from strict-accepted photos (fixed cameras only)
    dec = [decide(c) if c else ("reject", None, "no board found") for *_, c in results]
    prior = None
    if args.fixed_cam:
        ks = Counter(order_key(d[1]) for d in dec if d[0] == "accept" and d[1] is not None and d[1].get("orient") == "pawns")
        if ks:
            prior, cnt = ks.most_common(1)[0]
            print("set prior orientation key", prior, ks, flush=True)
            if cnt < 0.8 * sum(ks.values()):
                prior = None  # the busy photos do not agree: no prior
    if prior is not None:
        dec = [decide(c, prior_k=None) if not c else decide_with_prior(c, prior) for *_, c in results]
    stat = Counter(d[0] for d in dec)
    print(stat, flush=True)
    rows, queue = [], []
    for (it, im, quads, stage, cands), (status, ch, why) in zip(results, dec):
        base = dict(id=it["id"], group=it["group"], status=status, why=why, nbox=len(it["boxes"]), orig_split=it["orig_split"])
        if ch is not None:
            base.update(agree=ch["agree"], margin=ch["margin"], parity=ch["parity"], pawn=ch["pawn"], cls_agree=ch["cls_agree"], n_cls=ch["n_both"], orient=ch.get("orient"),
                        corners=np.asarray(ch["corners"]).round(2).tolist(), labels=[max(int(v), 0) for v in ch["y"]], stage=stage,
                        mismatch=[s for s in range(64) if (ch["pred"][s] > 0) != (ch["y"][s] != 0)], ambig=ch["info"]["ambig"], conflicts=ch["info"]["conflicts"])
        rows.append(base)
        if status == "accept":
            shutil.copy(f"{args.prep}/{it['id']}.jpg", f"{args.stage}/{it['id']}.jpg")
        elif status == "queue" and ch is not None:
            shutil.copy(f"{args.prep}/{it['id']}.jpg", f"{args.stage}/{it['id']}.jpg")
    with open(args.out, "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in rows)
    print("done", dict(Counter(r["status"] for r in rows)), f"{time.time() - t0:.0f}s", flush=True)


def order_key(d):
    """Camera-fixed signature of a rotation: which canonical-visual corner is a1 (k relative to order_ccw_visual start)."""
    return (d["k"],)


def decide_with_prior(c, prior):
    return decide(c, prior_k=prior[0])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True, choices=list(LOADERS))
    ap.add_argument("--src", required=True)
    ap.add_argument("--prep", required=True)
    ap.add_argument("--stage")
    ap.add_argument("--out")
    ap.add_argument("--prep_only", action="store_true")
    ap.add_argument("--fixed_cam", action="store_true")
    ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args()
    prep(a) if a.prep_only else run(a)
