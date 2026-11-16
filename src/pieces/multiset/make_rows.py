"""Phase A: rows for the OFFICIAL crop scripts (crop_yunker.py / crop_chessflow.py, run unchanged with --rows): ONE row per position (video, game, ply) = the middle one of its
frames (sorted by frame index), with board_box enlarged by 12% of its width/height on every side (clipped to the video) so that the 4 board corners are inside the crop.
overlay_box stays: the script blacks out the part of it inside the crop. Output: data/pieces/multiset/rows/<src>/data/<split>.jsonl"""
import collections
import json
import os

M = "data/pieces/multiset"
MARGIN = 0.12
for src, d in (("yunker", "yunker-chess"), ("chessflow", "chessflow")):
    for sp in ("train", "validation", "test"):
        pos = collections.defaultdict(list)
        for ln in open(f"{M}/meta/{d}/data/{sp}.jsonl"):
            r = json.loads(ln)
            pos[(r["video_id"], r["game"], r["ply"])].append(r)
        rows = []
        for rs in pos.values():
            rs.sort(key=lambda r: r["frame"])
            r = dict(rs[len(rs) // 2])
            x, y, w, h = r["board_box"]
            mx, my = round(MARGIN * w), round(MARGIN * h)
            x0, y0 = max(0, x - mx), max(0, y - my)
            x1, y1 = min(r["video_width"], x + w + mx), min(r["video_height"], y + h + my)
            r["board_box_orig"] = r["board_box"]
            r["board_box"] = [x0, y0, x1 - x0, y1 - y0]
            rows.append(r)
        rows.sort(key=lambda r: (r["video_id"], r["frame"]))
        os.makedirs(f"{M}/rows/{src}/data", exist_ok=True)
        with open(f"{M}/rows/{src}/data/{sp}.jsonl", "w") as f:
            f.writelines(json.dumps(r) + "\n" for r in rows)
        print(src, sp, len(rows), "positions,", len({r["video_id"] for r in rows}), "videos")
