# ruff: noqa
"""FEN-free pre-labelling of unlabelled real photos. Two independent square readers (DINOv2-L combined, ViT-S fine-tuned) on a BoardNet+lattice-refined board.
Per image -> one JSONL row: status (no_board | board), corners a1,h1,h8,a8 (px), elev/f, orientation (auto rule: light squares must be on each player's right, White nearer rank 1),
for each reader pred[64] (0 empty, 1-6 white PNBRQK, 7-12 black), conf[64] (type prob), top3[64]; agreement between readers.
Usage (GPU, via dibs): prelabel.py --images index.jsonl(file field `local`) --out out.jsonl [--reader-l ckpt] [--reader-s ckpt] [--board ckpt]
This does NOT assume the position is legal; a known FEN can only verify afterwards."""
import argparse, json, os, sys, time
import cv2, numpy as np, torch
HERE = os.path.dirname(os.path.abspath(__file__)); P = os.path.join(HERE, '..')
sys.path[:0] = [os.path.join(P, 'real', 'stress'), P, os.path.join(P, '..'), os.path.join(P, '..', 'board')]
from crop_models import make_net
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas
from models import BoardNet
from multiscale_detect import candidates
from refine import quad_ok, refine
from infer import decode_board
from pose import focal_elev, nadir_canvas
import multiscale_detect as _md
DEV = 'cuda'

def _board_probs_cpu(net, imgs_in):
    with torch.no_grad():
        return torch.sigmoid(net(imgs_in).float()).numpy()

def forward(net, canvas, rolled, q0, im):
    x = torch.from_numpy(canvas).permute(2, 0, 1).float()[None] / 255.0
    with torch.autocast('cuda', dtype=torch.float16, enabled=DEV == 'cuda'), torch.no_grad():
        if getattr(net, 'needs_nadir', False):
            hh, ww = im.shape[:2]; f = focal_elev(rolled, ww, hh)[0]
            K = np.array([[f, 0, ww / 2], [0, f, hh / 2], [0, 0, 1.0]])
            o = net(((x - 0.5) / 0.25).to(DEV), torch.from_numpy(nadir_canvas(rolled, K, q0))[None].to(DEV))
        else:
            o = net(((x - 0.5) / 0.25).to(DEV))
    return {k: v.float().cpu().numpy()[0] for k, v in o.items()}

def cell_lum(canvas):
    g = cv2.cvtColor(canvas, cv2.COLOR_BGR2GRAY).astype(float); S, mx, mt = 56, (640 / 56 - 8) / 2, 2.7; cell = np.zeros(64)
    for rc in range(8):
        for cc in range(8):
            y0, x0 = int((mt + rc + 0.3) * S), int((mx + cc + 0.3) * S); cell[rc * 8 + cc] = np.median(g[y0:y0 + int(0.4 * S), x0:x0 + int(0.4 * S)])
    return cell

def auto_k(oc, canvas, rolled):
    cell = cell_lum(canvas); best = []
    for k in range(4):
        q, i = canonical_quad(np.roll(rolled, -k, axis=0)); perm = canvas_perm(i)
        sl = np.zeros(64); sl[perm] = cell; r, f = np.divmod(np.arange(64), 8)
        typ, side, occ, cl = decode_board(oc, perm, 'lum'); o = typ > 0
        wr = (np.arange(64) // 8)[(side == 0) & o]; br = (np.arange(64) // 8)[(side == 1) & o]
        best.append((sl[(f + r) % 2 == 1].mean() - sl[(f + r) % 2 == 0].mean(), (br.mean() if len(br) else 3.5) - (wr.mean() if len(wr) else 3.5), k))
    cand = sorted(best, key=lambda t: -t[0])[:2]
    return max(cand, key=lambda t: t[1])[2], best

def read(oc, perm):
    typ, side, occ, cl = decode_board(oc, perm, 'lum')
    pred = np.where(typ == 0, 0, typ + 6 * (side == 1)); pt = np.exp(oc['type'] - oc['type'].max(-1, keepdims=True)); pt /= pt.sum(-1, keepdims=True)
    conf = np.zeros(64); top3 = [None] * 64
    # side for every square: cluster centroids of occupied squares -> nearest centroid; cluster->side from the occupied squares' decoded side
    e = oc['emb']; occm = typ[perm] > 0; cl_c = np.zeros(64, int); side_of = {}
    for ci in range(64):
        s_ = perm[ci]; 
    cl_c[perm] = cl; sd_c = np.zeros(64, int); sd_c[perm] = side
    cents = {}
    for c in (0, 1):
        m = (cl_c == c) & occm
        if m.any(): cents[c] = (e[m].mean(0), int(np.bincount(sd_c[m]).argmax()))
    for ci in range(64):
        sq = perm[ci]; conf[sq] = pt[ci].max(); o = np.argsort(-pt[ci])[:3]
        if cents:
            c = min(cents, key=lambda c: -float(e[ci] @ cents[c][0])); sd = cents[c][1]
        else: sd = 0
        top3[sq] = [[int(t + 6 * sd) if t > 0 else 0, round(float(pt[ci][t]), 4)] for t in o]
    return pred, conf, top3

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--images', required=True); ap.add_argument('--out', required=True)
    ap.add_argument('--board', default='/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/multiset/board_r2/board_last.pt')
    ap.add_argument('--detect-only', action='store_true'); ap.add_argument('--shard', default='0/1'); ap.add_argument('--fast', action='store_true', help='ViT-S only (reader L := S): cheap piece-count screening, not a label'); ap.add_argument('--device', default='cuda'); ap.add_argument('--reader-l', default=None); ap.add_argument('--reader-s', default='/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/real/stress/t2/vitft_full/squares/squares.pt')
    ap.add_argument('--arch-l', default='bb:dinov2_l'); ap.add_argument('--arch-s', default='dinos-ft-current'); ap.add_argument('--limit', type=int, default=0)
    a = ap.parse_args()
    DEV = a.device
    if DEV == 'cpu': _md.board_probs = _board_probs_cpu
    rows = [json.loads(l) for l in open(a.images)]
    if a.limit: rows = rows[:a.limit]
    _sh, _n = map(int, a.shard.split('/')); rows = rows[_sh::_n]
    done = set(json.loads(l)['local'] for l in open(a.out)) if os.path.exists(a.out) else set()
    bn = BoardNet().to(DEV).eval(); bn.load_state_dict(torch.load(a.board, map_location='cpu'))
    def mk(arch, ck):
        n = make_net(arch); n.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(ck, map_location='cpu').items()}); return n.to(DEV).eval()
    nl, ns = (None, None) if a.detect_only else ((lambda n: (n, n))(mk(a.arch_s, a.reader_s)) if a.fast else (mk(a.arch_l, a.reader_l), mk(a.arch_s, a.reader_s)))
    t0 = time.time()
    with open(a.out, 'a') as f:
        for n, r in enumerate(rows):
            if r['local'] in done: continue
            res = dict(local=r['local'], key=r.get('key'), status='no_board')
            try:
                im = cv2.imread(r['local']); res['shape'] = list(im.shape[:2]); best = None
                for zooms in ((1.0,), (1.0, 0.75, 1.4, 1.9)):
                    for c, nm in candidates(bn, im, zooms=zooms):
                        if not quad_ok(c, im.shape): continue
                        q, info = refine(im, c)
                        if info.get('accepted') and (best is None or info['inliers'] > best[1]['inliers']): best = (q, info)
                    if best: break
                if best and a.detect_only:
                    q, info = best; fe = focal_elev(order_ccw_visual(np.asarray(q, float)), im.shape[1], im.shape[0])
                    res.update(status='board', corners=np.asarray(q).tolist(), inliers=int(info['inliers']), rms_sq=float(info['rms_sq']), f=float(fe[0]), elev=float(fe[1]))
                elif best:
                    q, info = best; rolled = order_ccw_visual(np.asarray(q, float)); q0, i0 = canonical_quad(rolled); canvas = warp_canvas(im, q0)
                    ol, os_ = forward(nl, canvas, rolled, q0, im), forward(ns, canvas, rolled, q0, im)
                    k, ev = auto_k(ol, canvas, rolled); _, ik = canonical_quad(np.roll(rolled, -k, axis=0)); perm = canvas_perm(ik)
                    pl, cfl, t3l = read(ol, perm); ps, cfs, t3s = read(os_, perm)
                    fe = focal_elev(np.roll(rolled, -k, axis=0), im.shape[1], im.shape[0])
                    res.update(status='board', corners=np.roll(rolled, -k, axis=0).tolist(), inliers=int(info['inliers']), rms_sq=float(info['rms_sq']), f=float(fe[0]), elev=float(fe[1]),
                               orient_contrast=[float(max(e[0] for e in ev)), float(ev[k][0]), float(ev[k][1])], pred_l=pl.tolist(), conf_l=cfl.round(4).tolist(), top3_l=t3l,
                               pred_s=ps.tolist(), conf_s=cfs.round(4).tolist(), agree=int((pl == ps).sum()), n_occ_l=int((pl > 0).sum()))
            except Exception as e:
                res['status'] = 'error'; res['err'] = repr(e)[:120]
            f.write(json.dumps(res) + '\n'); f.flush()
            if n % 20 == 0: print(n, len(rows), f'{time.time() - t0:.0f}s', flush=True)
