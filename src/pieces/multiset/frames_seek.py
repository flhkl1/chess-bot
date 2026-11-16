# ruff: noqa: SIM115
"""Phase A (b): seek-based frame fetch. One `yt-dlp -g` stream URL per video, then one `ffmpeg -ss <time>` per wanted frame that writes the board crop directly
(board_box enlarged by MARGIN on each side, clipped to the frame; the part of overlay_box inside the crop blacked out as in the official crop script).
One frame per position (the middle frame of the position's rows). Resumable (existing jpgs skipped; per-video status lines in <out>/status.jsonl), polite
(generic User-Agent, back-off on errors, few videos in parallel). Crops are research-only, never committed.
  python frames_seek.py --meta data/pieces/multiset/meta/yunker-chess --src yunker --split train --out data/pieces/multiset/crops --videos ID1,ID2 --workers 2"""
import argparse
import collections
import json
import os
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor

MARGIN = 0.12
UA = "research-client/1.0"


def middle_rows(meta, split):
    pos = collections.defaultdict(list)
    for ln in open(f"{meta}/data/{split}.jsonl"):
        r = json.loads(ln)
        pos[(r["video_id"], r["game"], r["ply"])].append(r)
    vids = collections.defaultdict(list)
    for (v, _, _), rs in pos.items():
        rs.sort(key=lambda r: r["frame"])
        vids[v].append(rs[len(rs) // 2])
    return vids


def stream_url(vid, w, h, tries=3):
    fmt = f"bv*[height={h}][width={w}][vcodec^=avc1]/bv*[height={h}][width={w}]/bv*[height={h}]"
    for k in range(tries):
        p = subprocess.run(["yt-dlp", "-q", "--no-warnings", "--user-agent", UA, "-f", fmt, "-g", "--", vid], capture_output=True, text=True, timeout=120)
        if p.returncode == 0 and p.stdout.strip():
            return p.stdout.strip().splitlines()[0], None
        err = (p.stderr or "")[-200:]
        if any(s in err for s in ("Video unavailable", "Private video", "removed", "terminated", "not available")):
            return None, "unavailable"
        time.sleep(5 * 2**k)
    return None, "no_url:" + err.strip()[-80:]


def crop_args(r, vw, vh):
    x, y, w, h = r["board_box"]
    mx, my = round(MARGIN * w), round(MARGIN * h)
    x0, y0 = max(0, x - mx), max(0, y - my)
    x1, y1 = min(vw, x + w + mx), min(vh, y + h + my)
    cw, ch = x1 - x0, y1 - y0
    ox, oy, ow, oh = r["overlay_box"]
    ix0, iy0, ix1, iy1 = max(ox, x0), max(oy, y0), min(ox + ow, x1), min(oy + oh, y1)
    vf = f"crop={cw}:{ch}:{x0}:{y0}"
    if ix0 < ix1 and iy0 < iy1:
        vf += f",drawbox=x={ix0 - x0}:y={iy0 - y0}:w={ix1 - ix0}:h={iy1 - iy0}:color=black:t=fill"
    return vf, (x0, y0, cw, ch)


def fetch_video(vid, rows, out_dir):
    t0 = time.time()
    os.makedirs(out_dir, exist_ok=True)
    todo = [r for r in rows if not os.path.exists(f"{out_dir}/{r['id']}.jpg")]
    st = {"video": vid, "frames": len(rows), "todo": len(todo), "ok": 0, "fail": 0}
    if todo:
        url, err = stream_url(vid, rows[0]["video_width"], rows[0]["video_height"])
        if url is None:
            st.update(fail=len(todo), error=err, sec=time.time() - t0)
            return st
        for r in todo:
            vf, box = crop_args(r, r["video_width"], r["video_height"])
            out = f"{out_dir}/{r['id']}.jpg"
            for k in range(3):
                p = subprocess.run(["ffmpeg", "-v", "error", "-user_agent", UA, "-ss", f"{r['time']:.3f}", "-i", url, "-frames:v", "1", "-vf", vf, "-q:v", "2", "-y", out + ".part.jpg"],
                                   capture_output=True, text=True, timeout=180)
                if p.returncode == 0 and os.path.exists(out + ".part.jpg") and os.path.getsize(out + ".part.jpg") > 2000:
                    os.replace(out + ".part.jpg", out)
                    st["ok"] += 1
                    r["crop_box"] = box
                    break
                time.sleep(3 * 2**k)
            else:
                st["fail"] += 1
    st["sec"] = time.time() - t0
    return st


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--meta", required=True)
    ap.add_argument("--src", required=True)
    ap.add_argument("--split", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--videos", default=None)
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args()
    vids = middle_rows(a.meta, a.split)
    names = a.videos.split(",") if a.videos else sorted(vids)
    if a.limit:
        names = names[: a.limit]
    out = f"{a.out}/{a.src}/{a.split}"
    os.makedirs(out, exist_ok=True)
    done = set()
    sp = f"{out}/status.jsonl"
    if os.path.exists(sp):
        done = {json.loads(l)["video"] for l in open(sp) if json.loads(l).get("todo", 1) == 0 or json.loads(l).get("fail", 1) == 0}
    names = [n for n in names if n not in done]
    with ThreadPoolExecutor(a.workers) as ex, open(sp, "a") as f:
        for st in ex.map(lambda v: fetch_video(v, vids[v], out), names):
            f.write(json.dumps(st) + "\n")
            f.flush()
            print(st, flush=True)
