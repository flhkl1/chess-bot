"""Minimal LeRobot dataset reader (no lerobot install needed): pyarrow + av.

Handles codebase v2.x (data/chunk-XXX/episode_XXXXXX.parquet, videos/chunk-XXX/<key>/episode_XXXXXX.mp4)
and v3.0 (data/chunk-XXX/file-XXX.parquet, videos/<key>/chunk-XXX/file-XXX.mp4 with per-episode
timestamp ranges in meta/episodes). It also finds the root inside a Hugging Face cache folder.

  python lerobot_ds.py inspect data/kripner_king --out results/kripner_inspect
"""

import argparse
import glob
import json
import os
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq


def find_root(path):
    if os.path.exists(os.path.join(path, "meta", "info.json")):
        return path
    hits = sorted(glob.glob(os.path.join(path, "**", "meta", "info.json"), recursive=True))
    if not hits:
        raise FileNotFoundError(f"no meta/info.json under {path}")
    if len(hits) > 1:
        print(f"[lerobot_ds] {len(hits)} datasets found, using {os.path.dirname(os.path.dirname(hits[0]))}")
    return os.path.dirname(os.path.dirname(hits[0]))


def _read_jsonl(p):
    with open(p) as fh:
        return [json.loads(line) for line in fh if line.strip()]


class LeRobotDataset:
    def __init__(self, path):
        self.root = find_root(path)
        self.info = json.loads(Path(self.root, "meta", "info.json").read_text())
        self.version = str(self.info.get("codebase_version", "?"))
        self.v3 = self.version.startswith("v3")
        self.fps = self.info.get("fps")
        self.features = self.info.get("features", {})
        self.video_keys = [k for k, v in self.features.items() if v.get("dtype") == "video"]
        self.image_keys = [k for k, v in self.features.items() if v.get("dtype") == "image"]
        self._data = None
        self.episodes = self._load_episodes()
        self.tasks = self._load_tasks()

    # ---------- metadata ----------
    def _load_episodes(self):
        m = os.path.join(self.root, "meta")
        if os.path.exists(os.path.join(m, "episodes.jsonl")):
            return _read_jsonl(os.path.join(m, "episodes.jsonl"))
        files = sorted(glob.glob(os.path.join(m, "episodes", "**", "*.parquet"), recursive=True))
        if files:
            t = pa.concat_tables([pq.read_table(f) for f in files])
            return t.to_pylist()
        return []

    def _load_tasks(self):
        m = os.path.join(self.root, "meta")
        if os.path.exists(os.path.join(m, "tasks.jsonl")):
            return {d["task_index"]: d["task"] for d in _read_jsonl(os.path.join(m, "tasks.jsonl"))}
        p = os.path.join(m, "tasks.parquet")
        if os.path.exists(p):
            t = pq.read_table(p).to_pylist()
            out = {}
            for row in t:
                idx = row.get("task_index")
                task = row.get("task") or row.get("__index_level_0__")
                out[idx] = task
            return out
        return {}

    # ---------- tabular frames ----------
    @property
    def data(self):
        """All non-video columns as a pyarrow Table (small: joints, actions, indices)."""
        if self._data is None:
            files = sorted(glob.glob(os.path.join(self.root, "data", "**", "*.parquet"), recursive=True))
            self._data = pa.concat_tables([pq.read_table(f) for f in files], promote_options="default")
        return self._data

    def column(self, name):
        c = self.data.column(name).to_pylist()
        try:
            return np.asarray(c, np.float64)
        except (ValueError, TypeError):
            return c

    def episode_rows(self, ep):
        idx = np.asarray(self.data.column("episode_index").to_pylist())
        return np.nonzero(idx == ep)[0]

    # ---------- video ----------
    def _video_path_and_offset(self, key, ep):
        if not self.v3:
            tmpl = self.info.get(
                "video_path", "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4"
            )
            chunk = ep // self.info.get("chunks_size", 1000)
            return os.path.join(
                self.root, tmpl.format(episode_chunk=chunk, video_key=key, episode_index=ep)
            ), 0.0
        e = next(e for e in self.episodes if e["episode_index"] == ep)
        chunk = e.get(f"videos/{key}/chunk_index", 0)
        fidx = e.get(f"videos/{key}/file_index", 0)
        tmpl = self.info.get(
            "video_path", "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4"
        )
        path = os.path.join(self.root, tmpl.format(video_key=key, chunk_index=chunk, file_index=fidx))
        return path, float(e.get(f"videos/{key}/from_timestamp", 0.0))

    def frames(self, key, ep, frame_indices=None, max_frames=None):
        """Decode frames (RGB uint8) of one episode's video. frame_indices are episode-relative."""
        import av

        path, t0 = self._video_path_and_offset(key, ep)
        want = None if frame_indices is None else set(int(i) for i in frame_indices)
        out = {}
        with av.open(path) as c:
            s = c.streams.video[0]
            if t0 > 0:
                c.seek(int(t0 / s.time_base), stream=s, backward=True, any_frame=False)
            n_ep = len(self.episode_rows(ep))
            for fr in c.decode(s):
                t = float(fr.pts * s.time_base) - t0
                i = int(round(t * self.fps))
                if i < 0:
                    continue
                if i >= n_ep:
                    break
                if want is None or i in want:
                    out[i] = fr.to_ndarray(format="rgb24")
                if (want is not None and len(out) == len(want)) or (max_frames and len(out) >= max_frames):
                    break
        return out

    def summary(self):
        lines = [
            f"root: {self.root}",
            f"codebase_version: {self.version}  fps: {self.fps}",
            f"episodes: {len(self.episodes) or self.info.get('total_episodes')}  frames: {self.info.get('total_frames')}",
            "features:",
        ]
        for k, v in self.features.items():
            names = v.get("names")
            if isinstance(names, dict):
                names = list(names.values())[0] if names else None
            lines.append(
                f"  {k:40s} {v.get('dtype'):8s} {v.get('shape')}  {str(names)[:120] if names else ''}"
            )
        return "\n".join(lines)


def inspect(path, out):
    os.makedirs(out, exist_ok=True)
    ds = LeRobotDataset(path)
    rep = [ds.summary(), ""]
    # tasks: may encode the move ("pick king e1 ...") -> free labels
    rep.append(f"tasks ({len(ds.tasks)}):")
    for i, t in list(ds.tasks.items())[:15]:
        rep.append(f"  {i}: {t}")
    if ds.episodes:
        rep.append(f"\nepisode metadata keys: {sorted(ds.episodes[0].keys())[:40]}")
        rep.append(
            f"episode 0 meta: {json.dumps({k: v for k, v in ds.episodes[0].items() if not str(k).startswith('stats')}, default=str)[:800]}"
        )
        lens = [e.get("length") for e in ds.episodes if e.get("length") is not None]
        if lens:
            rep.append(
                f"episode length (frames): min {min(lens)} median {int(np.median(lens))} max {max(lens)}"
            )
    rep.append(f"\ndata columns: {ds.data.column_names}")
    for k in ("observation.state", "action"):
        if k in ds.data.column_names:
            a = ds.column(k)
            rep.append(f"{k}: shape {a.shape}\n  min {np.round(a.min(0), 2)}\n  max {np.round(a.max(0), 2)}")
    extra = [
        c
        for c in ds.data.column_names
        if c
        not in (
            "observation.state",
            "action",
            "timestamp",
            "frame_index",
            "episode_index",
            "index",
            "task_index",
        )
    ]
    for c in extra:
        vals = ds.data.column(c).to_pylist()
        rep.append(f"extra column {c}: e.g. {vals[:3]}")
    # sample frames from each camera
    try:
        import cv2

        for key in ds.video_keys:
            tiles = []
            eps = [e["episode_index"] for e in ds.episodes][:: max(1, len(ds.episodes) // 8)][:8] or [0]
            for ep in eps:
                fr = ds.frames(key, ep, frame_indices=[0])
                if 0 in fr:
                    tiles.append(cv2.resize(fr[0][..., ::-1], (320, 240)))
            if tiles:
                while len(tiles) % 4:
                    tiles.append(np.zeros_like(tiles[0]))
                sheet = np.vstack([np.hstack(tiles[i : i + 4]) for i in range(0, len(tiles), 4)])
                p = os.path.join(out, f"first_frames_{key.replace('.', '_')}.jpg")
                cv2.imwrite(p, sheet)
                rep.append(f"saved {p} (episodes {eps})")
            # full-res first frame for the board pipeline
            fr = ds.frames(key, eps[0], frame_indices=[0])
            if 0 in fr:
                cv2.imwrite(os.path.join(out, f"ep{eps[0]}_f0_{key.replace('.', '_')}.png"), fr[0][..., ::-1])
                rep.append(f"{key}: frame size {fr[0].shape}")
    except Exception as e:  # keep going; the report is still useful
        rep.append(f"video decode failed: {type(e).__name__}: {e}")
    text = "\n".join(str(r) for r in rep)
    Path(os.path.join(out, "report.txt")).write_text(text)
    print(text)
    return ds


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["inspect"])
    ap.add_argument("path")
    ap.add_argument("--out", default="results/inspect")
    a = ap.parse_args()
    inspect(a.path, a.out)
