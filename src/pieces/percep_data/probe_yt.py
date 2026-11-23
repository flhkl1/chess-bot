"""Streaming probe of YouTube event videos, one video at a time (<300 MB local): fetch ~20 keyframes from a 10-min window at 50% of the video
(ffmpeg over the yt-dlp stream URL under the shared /tmp/yt.lock, via harvest/fetch.py), score with BoardNet (CPU) + lattice refine + geometry gate,
push frames that have a board to Drive (images/yt_probe/<video>/), delete everything local, append one row to the results file.
Pauses while free disk < 5 GB. Usage: probe_yt.py <videos.jsonl (id,q,title,channel,dur)> <results.jsonl>"""
import json, os, shutil, subprocess, sys, time, glob
import cv2, numpy as np, torch
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'harvest'), HERE]
import prelabel as P
from physical_check import flatness
import fetch as F
P.DEV = 'cpu'; P._md.board_probs = P._board_probs_cpu
BOARD = '/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/multiset/board_r2/board_last.pt'
TMP = os.path.expanduser('~/.cache/claude-scratch/percep-data/yt/tmp')
bn = P.BoardNet().eval(); bn.load_state_dict(torch.load(BOARD, map_location='cpu'))
def gate(info, elev): return info['inliers'] >= 38 and 15 <= elev <= 80 and info['rms_sq'] > 0.002
def score_frame(im):
    best = None
    for c, nm in P.candidates(bn, im, zooms=(1.0,)):
        if not P.quad_ok(c, im.shape): continue
        q, info = P.refine(im, c)
        if info.get('accepted') and (best is None or info['inliers'] > best[1]['inliers']): best = (q, info)
    if not best: return None
    q, info = best; e = float(P.focal_elev(P.order_ccw_visual(np.asarray(q, float)), im.shape[1], im.shape[0])[1])
    fl = flatness(im, q)  # physical-board check: digital overlay boards are flat (<= 0.8), physical >= 1.4 on the probe frames; threshold 1.1 (provisional, 8 videos)
    return dict(inliers=int(info['inliers']), rms=float(info['rms_sq']), elev=e, flat=fl, ok=bool(gate(info, e) and fl >= 1.1), corners=np.asarray(q).tolist())
done = {json.loads(l)['id'] for l in open(sys.argv[2])} if os.path.exists(sys.argv[2]) else set()
vids = [json.loads(l) for l in open(sys.argv[1])]
for v in vids:
    if v['id'] in done: continue
    while shutil.disk_usage('/').free < 5e9: time.sleep(60)
    d = f"{TMP}/{v['id']}"; shutil.rmtree(d, ignore_errors=True); row = dict(id=v['id'], q=v['q'], title=v['title'], channel=v['channel'], dur=v['dur'])
    try:
        n = F.scan(v['id'], int(v['dur'] * 0.5), 600, 30, d, h=720); row['n_frames'] = n; keep = []; ok = []; lum = []
        for f in sorted(glob.glob(d + '/*.jpg')):
            im = cv2.imread(f)
            if im is None: continue
            r = score_frame(im)
            if r: keep.append((f, r)); ok.append(r) if r['ok'] else None
            if r and r['ok']: lum.append(float(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY).mean()))
        row.update(n_board=len(keep), n_ok=len(ok), board_frac=len(ok) / max(n, 1), elev=float(np.median([r['elev'] for r in ok])) if ok else None,
                   lum=float(np.median(lum)) if lum else None, frames=[os.path.basename(f) for f, r in keep if r['ok']][:20])
        row['score'] = (row['elev'] or 0) * row['board_frac']
        if ok:
            sel = os.path.join(d, 'keep'); os.makedirs(sel, exist_ok=True)
            for f, r in keep:
                if r['ok']: shutil.copy(f, sel)
            subprocess.run(['rclone', 'copy', sel, f"Pathfinder:chess_data/images/yt_probe/{v['id']}", '--stats', '0'], check=False)
    except Exception as e:
        row['error'] = repr(e)[:150]
    shutil.rmtree(d, ignore_errors=True)
    open(sys.argv[2], 'a').write(json.dumps(row) + '\n'); print(v['id'], row.get('n_ok'), row.get('elev'), flush=True)
