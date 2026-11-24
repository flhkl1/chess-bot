"""Baseline inventory of the combined manifests: rows, groups, look-clusters (set+board+light proxy), lighting and angle bins.
Usage: inventory.py <pergroup dir with clusters_<thr>.json> <thr> [manifest prefix dataset/manifests/combined]  -> prints JSON.
Diversity unit = DINOv2-small look cluster of one frame per group (centred embeddings, average linkage, cosine distance < thr), NOT the video/game count."""
import json, sys, collections, numpy as np
D, thr = sys.argv[1], sys.argv[2]; pref = sys.argv[3] if len(sys.argv) > 3 else 'dataset/manifests/combined'
cl = {(r['split'], r['source'], r['group']): r for r in json.load(open(f'{D}/clusters_{thr}.json'))}
def light(r):
    if r['L_mean'] < 85: return 'dim'
    if r['L_mean'] > 175 and r['L_p95'] >= 250: return 'bright/overexposed'
    if r['b'] > 22 or r['a'] > 18: return 'warm/coloured cast'
    return 'normal'
def angle(row):
    if row.get('elev') is not None: e = row['elev']
    else:
        c = np.array(row['corners'], float) if row.get('corners') else None
        if c is None: return 'unknown'
        w = (np.linalg.norm(c[1] - c[0]) + np.linalg.norm(c[3] - c[2])) / 2; h = (np.linalg.norm(c[3] - c[0]) + np.linalg.norm(c[2] - c[1])) / 2
        e = np.degrees(np.arcsin(min(1.0, min(w, h) / max(w, h))))  # foreshortening proxy
    return '>=75 (overhead)' if e >= 75 else '60-75' if e >= 60 else '45-60' if e >= 45 else '30-45' if e >= 30 else '<30'
out = {}
for s in ['train', 'val', 'test']:
    rows = [json.loads(l) for l in open(f'{pref}_{s}.jsonl')]
    L = collections.Counter(); A = collections.Counter(); cls = set(); gp = set(); miss = 0; lg = collections.defaultdict(set)
    for r in rows:
        k = (s, r['source'], r['group']); gp.add(k[1:])
        if k in cl: cls.add(cl[k]['cluster']); L[light(cl[k])] += 1; lg[light(cl[k])].add(cl[k]['cluster'])
        else: miss += 1; L['image unavailable'] += 1
        A[angle(r)] += 1
    out[s] = dict(rows=len(rows), groups=len(gp), look_clusters=len(cls), light_rows=dict(L), light_clusters={k: len(v) for k, v in lg.items()}, angle_rows=dict(A))
allc = {cl[k]['cluster'] for k in cl}
out['all'] = dict(rows=sum(out[s]['rows'] for s in 'train val test'.split()), groups=sum(out[s]['groups'] for s in 'train val test'.split()), look_clusters=len(allc))
print(json.dumps(out, indent=1))
