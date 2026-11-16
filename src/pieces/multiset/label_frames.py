# ruff: noqa: SIM115
"""Phase B: verified corners + orientation + 64 labels per multi-style frame, no human in the loop.
Per frame: (1) BoardNet candidates (letterbox zoom levels x horizontal flip), each refined by the lattice fit (refine.py: sub-pixel inner corners + RANSAC homography; kept
only if >= 25 inliers, RMS <= 0.06 square, sane quad); duplicates dropped. (2) For each refined candidate the board is rectified and an occupancy model reads the 64 squares
(the ViT-S fine-tuned of stress test T2; occupancy generalises at >= 99% on unseen sets, T5). (3) The known FEN's occupancy is compared with that reading under each of the 4
rotations of the board; the candidate+rotation with the most agreeing squares wins. (4) ACCEPT only if best agreement >= MIN_AGREE (62 of 64) AND the second-best rotation of
the winning candidate is at least MARGIN (6) squares worse (so the orientation is unambiguous). An accepted frame yields corners (a1,h1,h8,a8 in crop px) and 64 labels
(FEN piece placement: r*8+f, rank 1 first; classes 1-6 white PNBRQK, 7-12 black). Stage 1 uses zoom 1.0 (+flip) only, stage 2 (all zooms) is tried on failures.
  python label_frames.py --src yunker --split train --crops <dir>[,<dir>..] --rows data/pieces/multiset/rows/yunker --board <board.pt> --out <jsonl> [--shard k --nshard n]"""
import argparse
import json
import os
import sys
import time
import zlib

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
R = os.path.join(HERE, "..", "real", "stress")
sys.path[:0] = [R, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas
from models import BoardNet
from multiscale_detect import candidates as _candidates
from refine import quad_ok, refine

MIN_AGREE, MARGIN = 62, 6
import threading  # noqa: E402

GPU = threading.Lock()  # one process, several worker threads: the CPU-heavy lattice refinement runs in parallel, GPU forwards are serialised


def candidates(*args, **kw):
    with GPU:
        return _candidates(*args, **kw)

CH = {c: i + 1 for i, c in enumerate("PNBRQKpnbrqk")}


def fen_labels(fen):
    y = np.zeros(64, int)
    for k, row in enumerate(fen.split("/")):
        f = 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                y[(7 - k) * 8 + f] = CH[ch]
                f += 1
    return y


@torch.no_grad()
def occupancy(occ_net, canvases):
    GPU.acquire()
    x = torch.from_numpy(np.stack(canvases)).permute(0, 3, 1, 2).float() / 255.0
    with torch.autocast("cuda", dtype=torch.float16):
        o = occ_net(((x - 0.5) / 0.25).cuda())
    r = (o["type"].float().argmax(-1) > 0).cpu().numpy()  # (n, 64) canvas cell order
    GPU.release()
    return r


def evaluate(im, quads, occ_net, y):
    """quads: refined candidates. Returns best (agree, second, k, quad_index) over candidates and rotations."""
    canv, rolled = [], []
    for q in quads:
        rl = order_ccw_visual(np.asarray(q, float))
        qq, i = canonical_quad(rl)
        canv.append(warp_canvas(im, qq))
        rolled.append(rl)
    occ = occupancy(occ_net, canv)
    best = None
    for ci, rl in enumerate(rolled):
        ag = []
        for k in range(4):
            _, ik = canonical_quad(np.roll(rl, -k, axis=0))
            perm = canvas_perm(ik)
            pred = np.zeros(64, bool)
            pred[perm] = occ[ci]
            ag.append(int((pred == (y > 0)).sum()))
        o = np.argsort(ag)[::-1]
        cand = (ag[o[0]], ag[o[1]], int(o[0]), ci)
        if best is None or cand[0] - cand[1] * 0.0 > best[0] or (cand[0] == best[0] and cand[1] < best[1]):
            best = cand
    return best, rolled


def process(im, fen, board_net, occ_net):
    y = fen_labels(fen)
    res = {"accepted": False, "agree": 0, "second": 0, "stage": 0, "ncand": 0}
    for stage, zooms in ((1, (1.0,)), (2, (1.0, 0.75, 1.4, 1.9))):
        refined, seen = [], []
        for c, nm in candidates(board_net, im, zooms=zooms):
            if not quad_ok(c, im.shape):
                continue
            q, info = refine(im, c)
            if not info.get("accepted") or any(np.abs(q - s).max() < 3 for s in seen):
                continue
            seen.append(q)
            refined.append((q, info))
        res["ncand"], res["stage"] = len(refined), stage
        if not refined:
            continue
        best, rolled = evaluate(im, [q for q, _ in refined], occ_net, y)
        agree, second, k, ci = best
        res.update(agree=agree, second=second, k=k, inliers=refined[ci][1]["inliers"], rms_sq=refined[ci][1]["rms_sq"], corners=np.roll(rolled[ci], -k, axis=0).tolist())
        if agree >= MIN_AGREE and agree - second >= MARGIN:
            res["accepted"] = True
            return res, y
    return res, y


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    ap.add_argument("--split", required=True)
    ap.add_argument("--crops", required=True, help="comma separated crop dirs (<id>.jpg inside <dir>/<split>/)")
    ap.add_argument("--rows", required=True)
    ap.add_argument("--board", required=True)
    ap.add_argument("--occ_arch", default="dinos-ft-current")
    ap.add_argument("--occ_ckpt", default="results/pieces/real/stress/t2/vitft_full/squares/squares.pt")
    ap.add_argument("--out", required=True)
    ap.add_argument("--only_ids", default=None, help="json list of ids to (re)process, e.g. the rejected ones of the previous round")
    ap.add_argument("--shard", type=int, default=0)
    ap.add_argument("--nshard", type=int, default=1)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--threads", type=int, default=1)
    a = ap.parse_args()
    rows = {}
    for ln in open(f"{a.rows}/data/{a.split}.jsonl"):
        r = json.loads(ln)
        rows[r["id"]] = r
    files = {}
    for d in a.crops.split(","):
        sub = f"{d}/{a.split}" if os.path.isdir(f"{d}/{a.split}") else d
        for f in os.listdir(sub):
            if f.endswith(".jpg"):
                files[f[:-4]] = f"{sub}/{f}"
    ids = sorted(i for i in files if i in rows)
    if a.only_ids:
        keep = set(json.load(open(a.only_ids)))
        ids = [i for i in ids if i in keep]
    ids = [i for i in ids if zlib.crc32(i.encode()) % a.nshard == a.shard]  # stable shard: the crop set grows while the fetch runs
    if a.limit:
        ids = ids[: a.limit]
    done = set()
    import glob

    for fpath in glob.glob(os.path.join(os.path.dirname(a.out), f"{a.src}_{a.split}_*.jsonl")):  # earlier shards of the same round count as done
        done |= {json.loads(l)["id"] for l in open(fpath)}
    ids = [i for i in ids if i not in done]
    bn = BoardNet().cuda().eval()
    bn.load_state_dict(torch.load(a.board))
    on = make_net(a.occ_arch).cuda().eval()
    on.load_state_dict(torch.load(a.occ_ckpt))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    t0 = time.time()

    def work(i):
        if time.time() - os.path.getmtime(files[i]) < 60:
            return None  # still being written by the fetcher
        im = cv2.imread(files[i])
        if im is None:
            return None
        try:
            res, y = process(im, rows[i]["fen"], bn, on)
        except Exception as e:  # noqa: BLE001
            res = {"accepted": False, "error": repr(e)[:100]}
        res.update(id=i, src=a.src, split=a.split, video=rows[i]["video_id"], fen=rows[i]["fen"], shape=list(im.shape[:2]))
        return res

    from concurrent.futures import ThreadPoolExecutor

    with open(a.out, "a") as f, ThreadPoolExecutor(a.threads) as ex:
        for n, res in enumerate(ex.map(work, ids)):
            if res is None:
                continue
            f.write(json.dumps(res) + "\n")
            if n % 50 == 0:
                f.flush()
                print(n, len(ids), f"{time.time() - t0:.0f}s", flush=True)
