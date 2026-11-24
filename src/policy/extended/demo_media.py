#!/usr/bin/env python3
"""Frames and a side-by-side video (overhead | wrist) of chosen demos of a vla-chess sim dataset.

  python src/policy/extended/demo_media.py <dataset root> --episodes 0 1 2 --out results/pi05_extended
Writes <out>/demo_frames_ep<N>.png (6 evenly spaced frames, both cameras) and <out>/videos/demo_ep<N>.mp4 (gitignored: *.mp4).
"""
import argparse
import json
from pathlib import Path

import av
import numpy as np
import pandas as pd
from PIL import Image


def read_clip(path, t0, t1):
    """Frames of a (concatenated) video with timestamps in [t0, t1)."""
    out = []
    with av.open(str(path)) as c:
        st = c.streams.video[0]
        c.seek(int(max(0.0, t0 - 0.5) / st.time_base), stream=st)
        for fr in c.decode(video=0):
            t = float(fr.pts * st.time_base)
            if t >= t1 - 1e-6:
                break
            if t >= t0 - 1e-6:
                out.append(fr.to_ndarray(format="rgb24"))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("--episodes", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    root, out = Path(a.root), Path(a.out)
    (out / "videos").mkdir(parents=True, exist_ok=True)
    eps = pd.concat([pd.read_parquet(f) for f in sorted((root / "meta" / "episodes").rglob("*.parquet"))]).set_index("episode_index")
    vids = {}
    for cam in ("overhead", "wrist"):
        k = f"videos/observation.images.{cam}"
        vids[cam] = {e: read_clip(root / "videos" / f"observation.images.{cam}" / f"chunk-{int(eps.loc[e, k + '/chunk_index']):03d}" /
                                  f"file-{int(eps.loc[e, k + '/file_index']):03d}.mp4",
                                  float(eps.loc[e, k + "/from_timestamp"]), float(eps.loc[e, k + "/to_timestamp"])) for e in a.episodes}
    moves = json.loads((root / "meta" / "moves.json").read_text())["moves"]
    for e in a.episodes:
        n = min(len(vids["overhead"][e]), len(vids["wrist"][e]))
        pair = [np.concatenate([vids["overhead"][e][i], vids["wrist"][e][i]], 1) for i in range(n)]
        sel = np.linspace(0, len(pair) - 1, 6).astype(int)
        grid = np.concatenate([np.concatenate([pair[k] for k in sel[:3]], 1), np.concatenate([pair[k] for k in sel[3:]], 1)], 0)
        Image.fromarray(grid).resize((grid.shape[1] // 3, grid.shape[0] // 3)).save(out / f"demo_frames_ep{e}.png")
        with av.open(str(out / "videos" / f"demo_ep{e}.mp4"), "w") as c:
            s = c.add_stream("libx264", rate=30)
            s.width, s.height, s.pix_fmt = pair[0].shape[1], pair[0].shape[0], "yuv420p"
            for im in pair:
                for pk in s.encode(av.VideoFrame.from_ndarray(im, format="rgb24")):
                    c.mux(pk)
            for pk in s.encode():
                c.mux(pk)
        print(e, moves[str(e)]["task"], moves[str(e)]["label"], len(pair), "frames")


if __name__ == "__main__":
    main()
