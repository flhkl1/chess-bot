"""Full ChessReD (10,800 photos, CC BY-NC-SA 4.0, 4TU) streamed from the 24.6 GB remote zip by HTTP range (no full download).
Writes rows (id, fen, video_id=game) for all images and 1024-px copies of the images NOT in ChessReD2K (already in dataset/).
  python chessred_full.py --ann <annotations.json> --rows <dir> --out <crops_dir> [--limit N]"""
import argparse, io, json, os, sys, time, urllib.request, zipfile
import cv2, numpy as np
URL = "https://data.4tu.nl/file/99b5c721-280b-450b-b058-b2900b69a90f/6329e969-616e-48e3-b893-a0379d1c15ba"
CLS = {0: "P", 1: "R", 2: "N", 3: "B", 4: "Q", 5: "K", 6: "p", 7: "r", 8: "n", 9: "b", 10: "q", 11: "k"}

class Remote(io.RawIOBase):
    def __init__(s, url):
        r = urllib.request.urlopen(urllib.request.Request(url, headers={"Range": "bytes=0-0"}))
        s.size = int(r.headers["Content-Range"].split("/")[1]); s.url, s.pos = url, 0
    def seekable(s): return True
    def readable(s): return True
    def tell(s): return s.pos
    def seek(s, o, w=0):
        s.pos = o if w == 0 else s.pos + o if w == 1 else s.size + o; return s.pos
    def readinto(s, b):
        n = min(len(b), s.size - s.pos)
        if n <= 0: return 0
        for t in range(6):
            try:
                r = urllib.request.urlopen(urllib.request.Request(s.url, headers={"Range": f"bytes={s.pos}-{s.pos+n-1}"}), timeout=60)
                d = r.read(); break
            except Exception as e:
                time.sleep(3 * (t + 1))
        else: raise IOError("range read failed")
        b[:len(d)] = d; s.pos += len(d); return len(d)

def fen_of(pieces):
    g = [[None] * 8 for _ in range(8)]
    for p in pieces:
        if p["category_id"] == 12: continue
        pos = p["chessboard_position"]; g[int(pos[1]) - 1][ord(pos[0]) - 97] = CLS[p["category_id"]]
    rows = []
    for r in range(7, -1, -1):
        s, e = "", 0
        for f in range(8):
            if g[r][f] is None: e += 1
            else: s += (str(e) if e else "") + g[r][f]; e = 0
        rows.append(s + (str(e) if e else ""))
    return "/".join(rows)

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ann", required=True); ap.add_argument("--rows", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--limit", type=int, default=0); ap.add_argument("--shard", type=int, default=0); ap.add_argument("--nshard", type=int, default=1); ap.add_argument("--side", type=int, default=1024)
    a = ap.parse_args()
    d = json.load(open(a.ann))
    by = {}
    for p in d["annotations"]["pieces"]: by.setdefault(p["image_id"], []).append(p)
    imgs = {i["id"]: i for i in d["images"]}
    k2 = set(d["splits"]["chessred2k"]["train"]["image_ids"] + d["splits"]["chessred2k"]["val"]["image_ids"] + d["splits"]["chessred2k"]["test"]["image_ids"])
    split = {i: s for s in ("train", "val", "test") for i in d["splits"][s]["image_ids"]}
    os.makedirs(f"{a.rows}/data", exist_ok=True)
    rows = []
    for i, im in sorted(imgs.items()):
        stem = im["file_name"][:-4]
        rows.append({"id": stem, "video_id": f"G{im['game_id']:03d}", "fen": fen_of(by.get(i, [])), "split": split.get(i), "in_2k": i in k2, "path": im["path"], "camera": im["camera"], "image_id": i})
    if a.shard == 0:
      with open(f"{a.rows}/data/all.jsonl", "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in rows)
    todo = [r for r in rows if not r["in_2k"]]
    todo = todo[a.shard::a.nshard]
    if a.limit: todo = todo[:a.limit]
    od = f"{a.out}/all"; os.makedirs(od, exist_ok=True)
    z = zipfile.ZipFile(io.BufferedReader(Remote(URL), 1 << 22))
    names = {n.split("/")[-1]: n for n in z.namelist()}
    print(len(rows), "rows", len(todo), "to fetch; zip entries", len(names), flush=True)
    t0 = time.time()
    for n, r in enumerate(todo):
        out = f"{od}/{r['id']}.jpg"
        if os.path.exists(out): continue
        im = cv2.imdecode(np.frombuffer(z.read(names[r["id"] + ".jpg"]), np.uint8), 1)
        s = a.side / max(im.shape[:2])
        if s < 1: im = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        cv2.imwrite(out + ".tmp.jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 93]); os.rename(out + ".tmp.jpg", out)
        if n % 200 == 0: print(n, len(todo), f"{time.time()-t0:.0f}s", flush=True)
