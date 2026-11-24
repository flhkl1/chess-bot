"""Pick one representative frame per (split, source, group) from the combined manifests and copy it locally.
Repo-stored rows come from `git show origin/main:dataset/<path>`, Drive rows via one rclone --files-from call.
Writes <out>/index.jsonl: {key, split, source, group, path, store, n_rows, local}."""
import json, subprocess, sys, collections, os, pathlib
out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
groups = collections.defaultdict(list)
for s in ['train', 'val', 'test']:
    for l in open(f'dataset/manifests/combined_{s}.jsonl'):
        r = json.loads(l); groups[(s, r['source'], r['group'])].append(r)
rows, drive = [], []
for (s, src, g), rs in groups.items():
    r = sorted(rs, key=lambda x: x['path'])[len(rs) // 2]
    key = f'{s}__{src}__{g}'.replace('/', '_')
    loc = out / (key + '.jpg')
    rows.append(dict(key=key, split=s, source=src, group=g, path=r['path'], store=r.get('store', 'repo'), n_rows=len(rs), local=str(loc), elev=r.get('elev')))
    if not loc.exists():
        if r.get('store', 'repo') == 'drive': drive.append(r['path'])
        else:
            data = subprocess.run(['git', 'show', 'origin/main:dataset/' + r['path']], capture_output=True).stdout
            loc.write_bytes(data)
if drive:
    ff = out / 'files.txt'; ff.write_text('\n'.join(drive))
    subprocess.run(['rclone', 'copy', 'Pathfinder:chess_data/', str(out / '_drive'), '--files-from', str(ff), '--transfers', '8'], check=True)
    for r in rows:
        if r['store'] == 'drive':
            p = out / '_drive' / r['path']
            if p.exists(): os.replace(p, r['local'])
with open(out / 'index.jsonl', 'w') as f:
    for r in rows: f.write(json.dumps(r) + '\n')
print(len(rows), 'groups', sum(os.path.exists(r['local']) for r in rows), 'copied')
