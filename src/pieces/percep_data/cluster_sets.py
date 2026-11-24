"""Cluster per-group DINOv2 embeddings into 'set+board+look' clusters (diversity unit). Usage: cluster_sets.py <pergroup dir> <thr>"""
import json, sys, numpy as np, pathlib
from scipy.cluster.hierarchy import linkage, fcluster
d = pathlib.Path(sys.argv[1]); thr = float(sys.argv[2])
E = np.load(d / 'emb.npy'); E = E - E.mean(0); E /= np.linalg.norm(E, axis=1, keepdims=True); rows = [json.loads(l) for l in open(d / 'stats.jsonl')]
Z = linkage(E, 'average', metric='cosine'); cl = fcluster(Z, thr, 'distance')
for r, c in zip(rows, cl): r['cluster'] = int(c)
json.dump(rows, open(d / f'clusters_{thr}.json', 'w'))
import collections
n = collections.Counter(cl); print('thr', thr, 'clusters', len(n), 'singletons', sum(v == 1 for v in n.values()))
by = collections.defaultdict(lambda: collections.Counter())
for r in rows: by[r['source']][r['cluster']] += 1
for s, c in by.items(): print(s, 'groups', sum(c.values()), 'clusters', len(c))
