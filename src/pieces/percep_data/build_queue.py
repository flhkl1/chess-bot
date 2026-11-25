"""EYE-CHECK CHECKLIST (user rule 2026-11-23; every board is looked at on a grid sheet by a person BEFORE it is served; drop it if any is true):
  - not a chess board (xiangqi, draughts, tiles, floor) or the grid is not on the squares;
  - a figurative, themed or novelty set (animals, carved figures, character sets), or an abstract block set -> goes to the held_out_novelty bucket (dataset/novelty_boards.txt), never training;
  - a museum / display-case photo through glass, or a frame with several boards;
  - fewer than the minimum pieces, or the board mostly hidden by the arm / people.
build_queue.py <pre.jsonl> <index.jsonl> <out queue.jsonl> <n boards> [min predicted pieces] [exclude file of image keys (relative Drive paths)]: label_ui queue with ALL 64 squares per board (boards the user will confirm in full).
Boards: status=board, at most 2 per author, dimmest first. Item = {qid,image,corners,sq,guesses(top3 of the DINOv2-L reader with source tags),labels:null,note,group}.
The reader prefill is only a guess: answers are `human` (accept_all mode is recorded by the UI)."""
import json, os, sys
def source_note(key):
    if key.startswith('nlc_'): return 'LaCrosse (Kaggle nathanlacrosse/chess-vision-dataset, CC0) prefill'
    if key.startswith(('commons_', 'openverse_')): return 'CC photo (Wikimedia Commons / Openverse) prefill'
    return 'lerobot_hf prefill'
import collections
cnt = collections.Counter(); dsseen = set()
NOV = [l.strip() for l in open(__file__.rsplit('/src/', 1)[0] + '/dataset/novelty_boards.txt') if l.strip()]  # held_out_novelty images are never queued for training labels
pre = {json.loads(l)['local']: json.loads(l) for l in open(sys.argv[1])}
idx = [json.loads(l) for l in open(sys.argv[2])]; n = int(sys.argv[4]); minocc = int(sys.argv[5]) if len(sys.argv) > 5 else 0; excl = set(open(sys.argv[6]).read().split()) if len(sys.argv) > 6 else set(); seen = set(); boards = []
order = sys.argv[7] if len(sys.argv) > 7 else 'dim'
sortkey = (lambda r: (-(pre.get(r['local']) or {}).get('n_occ_l', 0), r['lum'])) if order == 'pieces' else (lambda r: r['lum'])
for r in sorted(idx, key=sortkey):
    if r.get('use', 'train_ok') != 'train_ok': continue  # eval-only (CC BY-NC-ND) images are not queued
    p = pre.get(r['local'])
    if not p or p['status'] != 'board' or cnt[r['author']] >= 2: continue
    if any(n in r['local'] for n in NOV): continue
    if p['n_occ_l'] < minocc or r['key'] in excl: continue  # batch 2+: >= 16 predicted pieces, skip boards already queued
    if not (p['inliers'] >= 38 and 15 <= p['elev'] <= float(os.environ.get('ELEV_MAX', 80)) and p['rms_sq'] > 0.002): continue  # geometry gate: degenerate or grazing lattice fits are false positives (seen on overlays)
    if r.get('dataset') in dsseen and not os.environ.get('ALLOW_SAME_DATASET'): continue
    dsseen.add(r.get('dataset')); cnt[r['author']] += 1; boards.append((r, p))
    if len(boards) >= n: break
with open(sys.argv[3], 'w') as f:
    for bi, (r, p) in enumerate(boards):
        for sq in range(64):
            g = [[c, pr, f"L {pr * 100:.0f}%" + (" S agrees" if p['pred_s'][sq] == c else " S differs")] for c, pr in p['top3_l'][sq]]
            f.write(json.dumps(dict(qid=f"lr{bi:02d}_{sq:02d}", image=r['local'], corners=p['corners'], sq=sq, guesses=g, labels=None, group=f"board {bi + 1}/{len(boards)}: " + r['key'].replace('__', ' ')[:48] + f" (lum {r['lum']:.0f})", note=source_note(r['key']))) + '\n')
print(len(boards), 'boards', len(boards) * 64, 'squares')
# hard-class coverage of this batch (prefill predictions, so approximate): queens, kings, bishops, pawns, rooks, knights
import collections as _c
cc = _c.Counter()
for r, p in boards:
    for v in p['pred_l']:
        if v: cc['PNBRQK'[(v - 1) % 6]] += 1
print('predicted pieces by type in this batch:', dict(cc), '| boards with a queen:', sum(any(v in (5, 11) for v in p['pred_l']) for r, p in boards), 'of', len(boards))
