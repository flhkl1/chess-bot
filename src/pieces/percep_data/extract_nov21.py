"""Synchronised multi-view frames from the nov21 ACT LeRobot datasets (release data-20261121). Per episode, at fixed fractions, one frame per camera at the SAME timestamp.
Usage: extract_nov21.py <nov21 dir> <out dir>. Writes <out>/<ds>/ep<k>_f<frac>_<cam>.jpg and <out>/frames.jsonl (group = session_run of the episode, so splits go by session)."""
import sys, json, csv, pathlib, av, cv2, numpy as np
import pyarrow.parquet as pq
root, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
FR = [0.02, 0.2, 0.4, 0.6, 0.98]; log = open(out / 'frames.jsonl', 'w')
for ds in sorted((root / 'data/lerobot/local').iterdir()):
    meta = {int(r['episode_index']): r for r in csv.DictReader(open(ds / 'meta/episode_labels.csv'))}
    tab = pq.read_table(ds / 'data/chunk-000/file-000.parquet', columns=['episode_index', 'timestamp']).to_pandas()
    cams = [p.name.split('observation.images.')[1] for p in (ds / 'videos').iterdir()]
    for ep, g in tab.groupby('episode_index'):
        t0, t1 = float(g.timestamp.iloc[0]), float(g.timestamp.iloc[-1])
        for cam in cams:
            vp = ds / f'videos/observation.images.{cam}/chunk-000/file-000.mp4'
            with av.open(str(vp)) as c:
                s = c.streams.video[0]
                for fr in FR:
                    t = t0 + fr * (t1 - t0); c.seek(int(t / s.time_base), stream=s, backward=True); img = None
                    for f in c.decode(s):
                        img = f
                        if f.time >= t: break
                    d = out / ds.name; d.mkdir(exist_ok=True); fn = f'ep{ep}_f{fr}_{cam}.jpg'
                    cv2.imwrite(str(d / fn), img.to_ndarray(format='bgr24'), [cv2.IMWRITE_JPEG_QUALITY, 92])
                    m = meta[int(ep)]
                    log.write(json.dumps(dict(file=f'{ds.name}/{fn}', dataset=ds.name, episode=int(ep), frac=fr, t=t, camera=cam, group=m['session_run'], piece=m['piece'], color=m['color'], square=m['square'], neighbors=m['neighbors'],
                                              licence='team-internal (private repo, shows people; do not publish)', source='release data-20261121')) + '\n')
print('ok')
