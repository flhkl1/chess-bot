"""Streaming probe for straight-down chess video: per video 3 windows (25/50/75% of the duration, 6 frames each at 20 s steps), BoardNet + lattice + gate + alternation + physical-board check,
camera elevation per frame, Haar face check (frames with a face are dropped and never stored), position dedupe (48x48 thumbnail of the rectified board), keepers to Drive images/yt_overhead/<id>/, local copies deleted.
Row per video: frames sampled, boards found, usable (gate + physical + no face), distinct positions, faces, elevation list. Pauses while free disk < 5 GB. Usage: probe_overhead.py <videos.jsonl> <results.jsonl>"""
import json, os, shutil, subprocess, sys, time, glob
import cv2, numpy as np, torch
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'harvest'), HERE]
import prelabel as P
from physical_check import flatness, is_physical
from board_check import alternation_snr
import fetch as F
P.DEV = 'cpu'; P._md.board_probs = P._board_probs_cpu
BOARD = '/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/multiset/board_r2/board_last.pt'
TMP = os.path.expanduser('~/.cache/claude-scratch/percep-data/yt2/tmp')
FACE = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')
bn = P.BoardNet().eval(); bn.load_state_dict(torch.load(BOARD, map_location='cpu'))
def faces(im):
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY); return len(FACE.detectMultiScale(g, 1.1, 5, minSize=(max(24, im.shape[1] // 40),) * 2))
def thumb(im, q):
    H = cv2.getPerspectiveTransform(np.asarray(q, np.float32), np.float32([[0, 0], [48, 0], [48, 48], [0, 48]])); return cv2.cvtColor(cv2.warpPerspective(im, H, (48, 48)), cv2.COLOR_BGR2GRAY).astype(np.float32)
def score(im):
    best = None
    for c, nm in P.candidates(bn, im, zooms=(1.0,)):
        if not P.quad_ok(c, im.shape): continue
        q, info = P.refine(im, c)
        if info.get('accepted') and (best is None or info['inliers'] > best[1]['inliers']): best = (q, info)
    if not best: return None
    q, info = best; e = float(P.focal_elev(P.order_ccw_visual(np.asarray(q, float)), im.shape[1], im.shape[0])[1])
    return dict(q=np.asarray(q), inl=int(info['inliers']), rms=float(info['rms_sq']), elev=e, flat=flatness(im, q), phys=bool(is_physical(im, q)), snr=alternation_snr(im, q))
done = {json.loads(l)['id'] for l in open(sys.argv[2])} if os.path.exists(sys.argv[2]) else set()
for v in [json.loads(l) for l in open(sys.argv[1])]:
    if v['id'] in done: continue
    while shutil.disk_usage('/').free < 5e9: time.sleep(60)
    d = f"{TMP}/{v['id']}"; shutil.rmtree(d, ignore_errors=True); row = dict(id=v['id'], title=v['title'], channel=v['channel'], dur=v['dur'], frames=0)
    try:
        fr = []
        for k, f0 in enumerate((0.25, 0.5, 0.75)):
            try: F.scan(v['id'], int(v['dur'] * f0), 120, 20, f"{d}/w{k}", h=720)
            except Exception as e: row.setdefault('scan_err', []).append(repr(e)[:60])
        thumbs = []; keep = []; elevs = []; nf = 0; nb = 0; nface = 0; usable = 0
        for f in sorted(glob.glob(d + '/w*/*.jpg')):
            im = cv2.imread(f)
            if im is None: continue
            nf += 1
            if faces(im): nface += 1; continue
            s = score(im)
            if not s: continue
            nb += 1; elevs.append(round(s['elev']))
            if not (s['inl'] >= 38 and 15 <= s['elev'] <= 95 and s['rms'] > 0.002 and s['phys'] and s['snr'] >= 1.0): continue
            usable += 1; t = thumb(im, s['q'])
            if any(np.abs(t - u).mean() < 6 for u in thumbs): continue
            thumbs.append(t); keep.append((f, s))
        row.update(frames=nf, boards=nb, faces=nface, usable=usable, distinct=len(keep), elev=elevs, elev_usable=[round(s['elev']) for f, s in keep])
        if keep:
            sel = os.path.join(d, 'keep'); os.makedirs(sel, exist_ok=True)
            for f, s in keep: shutil.copy(f, os.path.join(sel, f.split('/')[-2] + '_' + os.path.basename(f)))
            subprocess.run(['rclone', 'copy', sel, f"Pathfinder:chess_data/images/yt_overhead/{v['id']}", '--stats', '0'], check=False)
    except Exception as e:
        row['error'] = repr(e)[:150]
    shutil.rmtree(d, ignore_errors=True)
    open(sys.argv[2], 'a').write(json.dumps(row) + '\n'); print(v['id'], row.get('frames'), row.get('usable'), row.get('distinct'), flush=True)
