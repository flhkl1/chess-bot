"""build_queue.py <pre.jsonl> <index.jsonl> <out queue.jsonl> <n boards>: label_ui queue with ALL 64 squares per board (boards the user will confirm in full).
Boards: status=board, one per author, dimmest first. Item = {qid,image,corners,sq,guesses(top3 of the DINOv2-L reader with source tags),labels:null,note,group}.
The reader prefill is only a guess: answers are `human` (accept_all mode is recorded by the UI)."""
import json, sys
pre = {json.loads(l)['local']: json.loads(l) for l in open(sys.argv[1])}
idx = [json.loads(l) for l in open(sys.argv[2])]; n = int(sys.argv[4]); seen = set(); boards = []
for r in sorted(idx, key=lambda r: r['lum']):
    p = pre.get(r['local'])
    if not p or p['status'] != 'board' or r['author'] in seen: continue
    seen.add(r['author']); boards.append((r, p))
    if len(boards) >= n: break
with open(sys.argv[3], 'w') as f:
    for r, p in boards:
        for sq in range(64):
            g = [[c, pr, f"L {pr * 100:.0f}%" + (" S agrees" if p['pred_s'][sq] == c else " S differs")] for c, pr in p['top3_l'][sq]]
            f.write(json.dumps(dict(qid=f"{r['key']}#{sq}", image=r['local'], corners=p['corners'], sq=sq, guesses=g, labels=None, group=r['key'] + f" (lum {r['lum']:.0f})", note='lerobot_hf prefill')) + '\n')
print(len(boards), 'boards', len(boards) * 64, 'squares')
