"""Extract approach-stage frames from Kripner's wrist video (LeRobot v3, one AV1 file holds many episodes). For each episode in the file: frames at stage-relative times
(pick mark - 0.3 s, pick + 0.3, pick + 0.6, carry mark - 0.2 s = just before lift), from `language_persistent` subtask marks.  python wrist_frames.py VIDEO FILE_INDEX OUTDIR"""
import glob
import sys

import av
import numpy as np
import pyarrow.parquet as pq

video, fidx, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
R = "data/kripner_real"
meta = pq.read_table(glob.glob(f"{R}/meta/episodes/chunk-000/*.parquet")[0]).to_pandas()
meta = meta[meta["videos/observation.images.wrist/file_index"] == fidx]
want = []  # (video time, ep, tag)
data = {i: pq.read_table(f"{R}/data/chunk-000/file-{i:03d}.parquet", columns=["episode_index", "language_persistent", "frame_index"]).to_pandas() for i in sorted(set(meta["data/file_index"]))}
for _, m in meta.iterrows():
    d = data[m["data/file_index"]]
    e = d[d.episode_index == m.episode_index]
    marks = {s["content"].split()[0] + s["content"].split()[1]: s["timestamp"] for s in e["language_persistent"].iloc[0]}
    keys = list(marks)
    t0 = m["videos/observation.images.wrist/from_timestamp"]
    pick = [v for k, v in marks.items() if k.startswith("Pickup")]
    carry = [v for k, v in marks.items() if k.startswith("Carry")]
    if not pick or not carry:
        continue
    for tag, dt in (("p-0.3", pick[0] - 0.3), ("p+0.3", pick[0] + 0.3), ("p+0.6", pick[0] + 0.6), ("c-0.2", carry[0] - 0.2)):
        want.append((t0 + max(dt, 0), int(m.episode_index), tag))
want.sort()
c = av.open(video)
st = c.streams.video[0]
i = 0
for fr in c.decode(st):
    t = float(fr.pts * st.time_base)
    while i < len(want) and want[i][0] <= t + 1e-3:
        fr.to_image().save(f"{out}/ep{want[i][1]:03d}_{want[i][2]}.jpg", quality=92)
        i += 1
    if i >= len(want):
        break
print("saved", i, "of", len(want))
