"""Builds tiny fake LeRobot datasets (v2.1 and v3.0 layouts) and runs the reader on them."""

import json
import os
import sys
import tempfile
from pathlib import Path

import av
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

sys.path.insert(0, os.path.dirname(__file__))
from lerobot_ds import LeRobotDataset

FPS, W, H = 10, 64, 48


def write_video(path, n, start_val=0):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with av.open(path, "w") as c:
        s = c.add_stream("mpeg4", rate=FPS)
        s.width, s.height, s.pix_fmt = W, H, "yuv420p"
        for i in range(n):
            img = np.full((H, W, 3), (start_val + i) * 8 % 256, np.uint8)  # frame id encoded as brightness
            for p in s.encode(av.VideoFrame.from_ndarray(img, format="rgb24")):
                c.mux(p)
        for p in s.encode():
            c.mux(p)


def features():
    return {
        "observation.state": {"dtype": "float32", "shape": [6], "names": [f"j{i}" for i in range(6)]},
        "action": {"dtype": "float32", "shape": [6]},
        "observation.images.top": {"dtype": "video", "shape": [H, W, 3]},
    }


def table(ep_lens):
    rows = {
        "observation.state": [],
        "action": [],
        "episode_index": [],
        "frame_index": [],
        "timestamp": [],
        "task_index": [],
    }
    for ep, n in enumerate(ep_lens):
        for i in range(n):
            rows["observation.state"].append(list(np.random.rand(6).astype(np.float32)))
            rows["action"].append(list(np.random.rand(6).astype(np.float32)))
            rows["episode_index"].append(ep)
            rows["frame_index"].append(i)
            rows["timestamp"].append(i / FPS)
            rows["task_index"].append(ep % 2)
    return pa.table(rows)


def make_v2(root, ep_lens):
    os.makedirs(f"{root}/meta", exist_ok=True)
    Path(f"{root}/meta/info.json").write_text(
        json.dumps(
            {
                "codebase_version": "v2.1",
                "fps": FPS,
                "features": features(),
                "total_episodes": len(ep_lens),
                "chunks_size": 1000,
                "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4",
            },
        )
    )
    with open(f"{root}/meta/episodes.jsonl", "w") as fh:
        for ep, n in enumerate(ep_lens):
            fh.write(json.dumps({"episode_index": ep, "length": n, "tasks": ["move king e1 to e2"]}) + "\n")
    with open(f"{root}/meta/tasks.jsonl", "w") as fh:
        fh.write(json.dumps({"task_index": 0, "task": "move king e1 to e2"}) + "\n")
        fh.write(json.dumps({"task_index": 1, "task": "move king e2 to e3"}) + "\n")
    t = table(ep_lens)
    os.makedirs(f"{root}/data/chunk-000", exist_ok=True)
    ep = np.array(t.column("episode_index").to_pylist())
    for e in range(len(ep_lens)):
        pq.write_table(t.take(np.nonzero(ep == e)[0]), f"{root}/data/chunk-000/episode_{e:06d}.parquet")
        write_video(
            f"{root}/videos/chunk-000/observation.images.top/episode_{e:06d}.mp4", ep_lens[e], start_val=e * 5
        )


def make_v3(root, ep_lens):
    os.makedirs(f"{root}/meta/episodes/chunk-000", exist_ok=True)
    Path(f"{root}/meta/info.json").write_text(
        json.dumps(
            {
                "codebase_version": "v3.0",
                "fps": FPS,
                "features": features(),
                "total_episodes": len(ep_lens),
                "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
            },
        )
    )
    eps, t0 = [], 0.0
    for e, n in enumerate(ep_lens):
        eps.append(
            {
                "episode_index": e,
                "length": n,
                "videos/observation.images.top/chunk_index": 0,
                "videos/observation.images.top/file_index": 0,
                "videos/observation.images.top/from_timestamp": t0,
                "videos/observation.images.top/to_timestamp": t0 + n / FPS,
            }
        )
        t0 += n / FPS
    pq.write_table(pa.Table.from_pylist(eps), f"{root}/meta/episodes/chunk-000/file-000.parquet")
    pq.write_table(
        pa.table({"task_index": [0, 1], "task": ["move king e1 to e2", "move king e2 to e3"]}),
        f"{root}/meta/tasks.parquet",
    )
    os.makedirs(f"{root}/data/chunk-000", exist_ok=True)
    pq.write_table(table(ep_lens), f"{root}/data/chunk-000/file-000.parquet")
    # one concatenated video; frame brightness = global frame number
    write_video(f"{root}/videos/observation.images.top/chunk-000/file-000.mp4", sum(ep_lens), start_val=0)


if __name__ == "__main__":
    lens = [7, 5, 9]
    for name, mk in (("v2", make_v2), ("v3", make_v3)):
        d = tempfile.mkdtemp()
        mk(os.path.join(d, "hub", "snap"), lens)  # nested, like the HF cache
        ds = LeRobotDataset(d)
        assert len(ds.episodes) == 3 and ds.tasks[1] == "move king e2 to e3", (ds.episodes, ds.tasks)
        assert len(ds.episode_rows(2)) == 9
        fr = ds.frames("observation.images.top", 1)
        assert sorted(fr) == list(range(5)), sorted(fr)
        # first frame of ep 1: v2 -> brightness 5*8=40 ; v3 -> global frame 7 -> 56
        expect = 40 if name == "v2" else 56
        got = fr[0].mean()
        assert abs(got - expect) < 6, (name, got, expect)
        last = ds.frames("observation.images.top", 2, frame_indices=[8])
        assert list(last) == [8]
        print(f"{name}: ok  (ep1 f0 brightness {got:.0f}, expected {expect})")
